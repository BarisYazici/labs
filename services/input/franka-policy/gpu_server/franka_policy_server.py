#!/usr/bin/env python3
"""Remote ACT inference server for the labs `franka-policy` ROS 2 stack.

Runs on the GPU workstation. It
is a **standalone, non-ROS** process: it has ZERO dependency on the labs
`franka_policy` package, so the `gpu_server/` folder can be copied anywhere and run by itself.

It speaks the websocket+msgpack wire protocol frozen in the remote ACT
inference design contract §5.4:

    request  {"kind":"metadata"}
        -> {"protocol_version":1, "contract_name":<str>,
            "state_dim":<int>, "action_dim":<int>,
            "checkpoint_identity":<nonempty str>}
    request  {"kind":"predict","state":<backend-native f32>,
              "images":{"wrist":<jpeg bytes>,
                        "exterior_1":<jpeg bytes>,
                        "exterior_2":<jpeg bytes>},
              "task":<str>}
        -> {"actions":<backend-native f32>, "predict_ms":<float>}
    request  {"kind":"reset"}  -> {"ok": true}
    request  {"kind":"ping"}   -> {"ok": true}

One msgpack message per call, websocket `compression=None`, `max_size=None`.

The model loading + image decode + predict logic mirror the PROVEN old
zerorpc server, adapted from the original DROID lerobot collection inference
server, bit-for-bit; only the transport changed (zerorpc -> websocket+msgpack).

------------------------------------------------------------------------------
TRAIN / SERVE IMAGE-DECODE PARITY (critical — do not "fix" this):
    The labs obs-builder JPEG-encodes each camera frame with
        cv2.imencode(".jpg", img_bgr)
    and sends the raw bytes. This server recovers pixels with
        cv2.imdecode(buf, cv2.IMREAD_COLOR)
    and feeds the result DIRECTLY to the policy with NO cv2.cvtColor. That is
    the EXACT same encode->decode round-trip the dataset recorder and the old
    local/remote inference used, so the policy sees bit-identical pixels at
    train and serve time. The channel order is whatever cv2 produced at
    collection time (BGR byte order); because both ends use the identical cv2
    round-trip, adding a colour conversion here would BREAK train/serve parity.
    => never insert cvtColor; never reorder channels.
------------------------------------------------------------------------------

Import/runnable without a GPU:
    * The websocket + msgpack-codec layer imports with only
      numpy + msgpack + websockets present (torch/lerobot/cv2 are lazy).
    * `--dry-run` serves deterministic contract-width actions with NO model load,
      so the wire protocol can be smoke-tested anywhere.

Self-check (no torch needed):
    python franka_policy_server.py --self-check
Run for real on the GPU workstation:
    python franka_policy_server.py \
        --ckpt /path/to/checkpoints/.../pretrained_model \
        --bind tcp://0.0.0.0:8765 --temporal-ensemble 0.01
"""

from __future__ import annotations

import argparse
import asyncio
import logging
import time

import numpy as np

# ─────────────────────────────────────────────────────────────────────────────
# msgpack-numpy codec  (VENDORED — keep byte-compatible with the labs client)
#
# SOURCE OF TRUTH: services/input/franka-policy/src/franka_policy/transport/base.py
# which itself mirrors openpi's `openpi_client/msgpack_numpy.py`
# (raw tobytes + dtype.str + shape; no pickle fallback). This copy exists so the
# GPU server has zero dependency on the labs ROS package. If you change the
# encoding here, change it in transport/base.py too — the two MUST stay
# byte-identical or the wire breaks.
# ─────────────────────────────────────────────────────────────────────────────
import functools

import msgpack


def _pack_array(obj):
    if isinstance(obj, (np.ndarray, np.generic)) and obj.dtype.kind in ("V", "O", "c"):
        raise ValueError(f"Unsupported dtype: {obj.dtype}")
    if isinstance(obj, np.ndarray):
        return {
            b"__ndarray__": True,
            b"data": obj.tobytes(),
            b"dtype": obj.dtype.str,
            b"shape": obj.shape,
        }
    if isinstance(obj, np.generic):
        return {
            b"__npgeneric__": True,
            b"data": obj.item(),
            b"dtype": obj.dtype.str,
        }
    return obj


def _unpack_array(obj):
    if b"__ndarray__" in obj:
        return np.ndarray(buffer=obj[b"data"], dtype=np.dtype(obj[b"dtype"]), shape=obj[b"shape"])
    if b"__npgeneric__" in obj:
        return np.dtype(obj[b"dtype"]).type(obj[b"data"])
    return obj


Packer = functools.partial(msgpack.Packer, default=_pack_array)
packb = functools.partial(msgpack.packb, default=_pack_array)
unpackb = functools.partial(msgpack.unpackb, object_hook=_unpack_array, raw=False)


log = logging.getLogger("franka_policy_server")


# ─────────────────────────────────────────────────────────────────────────────
# Policy backends
# ─────────────────────────────────────────────────────────────────────────────
class DryRunPolicy:
    """No-torch stub: deterministic fake actions so the wire layer is testable
    anywhere. Returns a stable, slightly state-dependent chunk so a client can
    sanity-check shapes/round-trips without a GPU or checkpoint."""

    def __init__(self, state_dim: int = 10, action_dim: int = 10, chunk: int = 1):
        self.state_dim = int(state_dim)
        self.action_dim = int(action_dim)
        self.chunk = max(1, int(chunk))
        self.roles = ["wrist", "exterior_1", "exterior_2"]
        self._resets = 0
        log.info("[dry-run] fake policy: chunk=%d roles=%s", self.chunk, self.roles)

    def reset(self):
        self._resets += 1

    def predict(self, state, jpegs, task):
        s = np.asarray(state, dtype=np.float32).reshape(-1)
        base = np.zeros(self.action_dim, dtype=np.float32)
        n = min(self.action_dim, s.shape[0])
        base[:n] = s[:n]  # echo state so the client sees something deterministic
        actions = np.stack([base for _ in range(self.chunk)], axis=0).astype(np.float32)
        return actions


class ActPolicy:
    """Real ACT backend. Loads the lerobot checkpoint and runs predict EXACTLY
    like the original DROID lerobot collection inference server (same cv2.imdecode,
    same predict_action, same temporal-ensemble option)."""

    def __init__(self, ckpt, device, chunk, temporal_ensemble):
        import cv2  # lazy

        self._cv2 = cv2
        self._device = device
        self._chunk = max(1, int(chunk or 1))
        self.policy, self.pre, self.post, self.torch = self._load(
            ckpt, device, temporal_ensemble
        )
        if temporal_ensemble is not None and self._chunk != 1:
            log.warning("--temporal-ensemble forces single-action output; ignoring --chunk=%d",
                        self._chunk)
            self._chunk = 1
        # Dimensions are properties of the loaded checkpoint, not a server-side
        # accepted-width list. Semantic identity is supplied separately by the
        # required --contract-name argument and is never inferred from shape.
        state_feat = self.policy.config.input_features.get("observation.state")
        action_feat = self.policy.config.output_features.get("action")
        if state_feat is None or action_feat is None:
            raise SystemExit(
                "checkpoint must define input observation.state and output action features"
            )
        self.state_dim = int(state_feat.shape[0])
        self.action_dim = int(action_feat.shape[0])
        if self.state_dim <= 0 or self.action_dim <= 0:
            raise SystemExit("checkpoint state/action feature dimensions must be positive")
        log.info("checkpoint dimensions: state=%d action=%d",
                 self.state_dim, self.action_dim)

        self._image_keys = sorted(
            k for k in self.policy.config.input_features
            if k.startswith("observation.images.")
        )
        self.roles = [k.split("observation.images.")[1] for k in self._image_keys]
        self.reset()
        te = self.policy.config.temporal_ensemble_coeff
        log.info("ckpt=%s", ckpt)
        log.info("device=%s chunk_size=%s n_action_steps=%s temporal_ensemble=%s out_chunk=%d",
                 device, self.policy.config.chunk_size, self.policy.config.n_action_steps,
                 te if te is not None else "off", self._chunk)
        log.info("image keys: %s", self._image_keys)

    @staticmethod
    def _load(ckpt, device, temporal_ensemble):
        import torch
        from lerobot.policies.act.modeling_act import ACTPolicy, ACTTemporalEnsembler
        from lerobot.policies.factory import make_pre_post_processors

        policy = ACTPolicy.from_pretrained(ckpt)
        policy.config.device = device

        # Temporal ensembling (ACT-native smoothing): re-infer every step, blend
        # overlapping chunk predictions. Inference-only; ensembler must be built
        # by hand because the saved config had temporal_ensemble_coeff=None.
        # Requires n_action_steps=1. (Mirrors the old inference_server.)
        if temporal_ensemble is not None:
            coeff = float(temporal_ensemble)
            policy.config.temporal_ensemble_coeff = coeff
            policy.config.n_action_steps = 1
            policy.temporal_ensembler = ACTTemporalEnsembler(coeff, policy.config.chunk_size)

        policy.to(device)
        policy.eval()
        preprocessor, postprocessor = make_pre_post_processors(
            policy_cfg=policy.config,
            pretrained_path=ckpt,
            preprocessor_overrides={"device_processor": {"device": device}},
        )
        return policy, preprocessor, postprocessor, torch

    def reset(self):
        """Clear chunk queue / temporal ensembler — call at every episode start."""
        self.policy.reset()
        self.pre.reset()
        self.post.reset()

    def _build_obs(self, state, jpegs):
        obs = {"observation.state": np.asarray(state, dtype=np.float32).reshape(-1)}
        for key in self._image_keys:
            role = key.split("observation.images.")[1]
            buf = jpegs[role]
            arr = np.frombuffer(buf, np.uint8)
            # PARITY: identical decode round-trip to training; NO cvtColor.
            obs[key] = self._cv2.imdecode(arr, self._cv2.IMREAD_COLOR)
        return obs

    def _predict_one(self, obs, task):
        from lerobot.utils.control_utils import predict_action

        action = predict_action(
            obs, self.policy, self.torch.device(self._device), self.pre, self.post,
            use_amp=False, task=task, robot_type="fr3",
        )
        return np.asarray(action.detach().to("cpu").numpy(), dtype=np.float32).reshape(-1)

    def predict(self, state, jpegs, task):
        """Run one contract-native state through the loaded checkpoint.

        Default chunk=1 returns a single action (bit-for-bit like the old
        server). chunk>1 pops N consecutive actions from the policy's action
        queue (open-loop chunk) using the SAME observation — faithful to
        lerobot n_action_steps semantics; only valid with temporal ensembling
        OFF (enforced in __init__)."""
        obs = self._build_obs(state, jpegs)
        rows = [self._predict_one(obs, task) for _ in range(self._chunk)]
        return np.stack(rows, axis=0).astype(np.float32)


# ─────────────────────────────────────────────────────────────────────────────
# Websocket server
# ─────────────────────────────────────────────────────────────────────────────
class PolicyServer:
    def __init__(self, backend, contract_name, checkpoint_identity):
        self._backend = backend
        self._metadata = {
            "protocol_version": 1,
            "contract_name": contract_name,
            "state_dim": int(backend.state_dim),
            "action_dim": int(backend.action_dim),
            "checkpoint_identity": checkpoint_identity,
        }
        self._n = 0

    async def handle(self, websocket):
        peer = getattr(websocket, "remote_address", None)
        log.info("connection opened from %s", peer)
        try:
            async for raw in websocket:
                reply = self._dispatch(raw)
                await websocket.send(packb(reply))
        except Exception as exc:  # noqa: BLE001
            # websockets.ConnectionClosed and friends land here; log and move on.
            log.info("connection from %s closed (%s)", peer, type(exc).__name__)

    def _dispatch(self, raw):
        try:
            msg = unpackb(raw)
        except Exception as exc:  # noqa: BLE001
            log.warning("undecodable message: %s", exc)
            return {"ok": False, "error": f"bad msgpack: {exc}"}

        if not isinstance(msg, dict):
            return {
                "ok": False,
                "error": (
                    "request must be a mapping, "
                    f"got {type(msg).__name__}"
                ),
            }
        kind = msg.get("kind")
        if not isinstance(kind, str):
            return {"ok": False, "error": "request kind must be a string"}
        if kind == "ping":
            return {"ok": True}
        if kind == "metadata":
            return dict(self._metadata)
        if kind == "reset":
            try:
                self._backend.reset()
            except Exception as exc:  # noqa: BLE001
                log.exception("reset failed")
                return {"ok": False, "error": f"reset failed: {exc}"}
            log.info("reset")
            return {"ok": True}
        if kind == "predict":
            return self._predict(msg)
        return {"ok": False, "error": f"unknown kind: {kind!r}"}

    def _predict(self, msg):
        t0 = time.perf_counter()
        try:
            state = msg["state"]
            images = msg["images"]
            task = msg.get("task", "")
            # msgpack may hand us str or bytes keys depending on the packer; the
            # vendored codec uses raw=False so keys arrive as str.
            jpegs = {(k.decode() if isinstance(k, bytes) else k):
                     (bytes(v) if not isinstance(v, (bytes, bytearray)) else bytes(v))
                     for k, v in images.items()}
            actions = self._backend.predict(state, jpegs, task)
            actions = np.ascontiguousarray(np.asarray(actions, dtype=np.float32))
            if actions.ndim == 1:
                actions = actions.reshape(1, -1)
        except Exception as exc:  # noqa: BLE001
            log.exception("predict failed")
            return {"ok": False, "error": f"predict failed: {exc}"}
        ms = (time.perf_counter() - t0) * 1000.0
        self._n += 1
        log.info("predict #%d -> actions%s in %.1f ms", self._n, tuple(actions.shape), ms)
        return {"actions": actions, "predict_ms": float(ms)}


# ─────────────────────────────────────────────────────────────────────────────
# CLI / bootstrap
# ─────────────────────────────────────────────────────────────────────────────
def parse_bind(bind: str):
    """Accept 'tcp://0.0.0.0:8765', 'ws://0.0.0.0:8765', '0.0.0.0:8765' or
    'host:port' -> (host, port)."""
    s = bind.strip()
    for scheme in ("tcp://", "ws://", "wss://", "http://"):
        if s.startswith(scheme):
            s = s[len(scheme):]
            break
    if "/" in s:
        s = s.split("/", 1)[0]
    if ":" not in s:
        raise ValueError(f"--bind must be host:port, got {bind!r}")
    host, _, port = s.rpartition(":")
    host = host or "0.0.0.0"
    return host, int(port)


def build_backend(args):
    if not args.contract_name:
        raise SystemExit(
            "--contract-name is required for both real and --dry-run startup"
        )
    if args.dry_run:
        return DryRunPolicy(state_dim=10, action_dim=10, chunk=args.chunk or 1)
    if not args.ckpt:
        raise SystemExit("--ckpt is required unless --dry-run is set")
    return ActPolicy(args.ckpt, args.device, args.chunk, args.temporal_ensemble)


async def _serve(host, port, server):
    import websockets  # lazy so --self-check works without it if needed

    log.info("listening on ws://%s:%d", host, port)
    async with websockets.serve(server.handle, host, port,
                                compression=None, max_size=None):
        await asyncio.Future()  # run forever


def self_check():
    """In-process metadata/reset/predict check — no network and no torch."""
    backend = DryRunPolicy(state_dim=10, action_dim=10, chunk=2)
    srv = PolicyServer(
        backend,
        contract_name="droid_ft5",
        checkpoint_identity="self-check://dry-run",
    )
    # ping
    assert unpackb(packb(srv._dispatch(packb({"kind": "ping"}))))["ok"] is True
    # metadata (must not call prediction)
    metadata = unpackb(packb(srv._dispatch(packb({"kind": "metadata"}))))
    assert metadata == {
        "protocol_version": 1,
        "contract_name": "droid_ft5",
        "state_dim": 10,
        "action_dim": 10,
        "checkpoint_identity": "self-check://dry-run",
    }
    assert srv._n == 0
    # reset
    assert srv._dispatch(packb({"kind": "reset"}))["ok"] is True
    # predict round-trip
    state = np.arange(10, dtype=np.float32)
    req = {"kind": "predict", "state": state,
           "images": {"wrist": b"x", "exterior_1": b"y", "exterior_2": b"z"},
           "task": "demo"}
    reply = unpackb(packb(srv._dispatch(packb(req))))
    acts = reply["actions"]
    assert acts.shape == (2, 10), acts.shape
    assert acts.dtype == np.float32, acts.dtype
    assert np.allclose(acts[0], state)
    assert isinstance(reply["predict_ms"], float)
    print(
        "[self-check] OK: metadata/reset/predict protocol -> actions",
        acts.shape,
    )


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--ckpt", default=None, help="path to lerobot pretrained_model dir")
    ap.add_argument(
        "--contract-name",
        choices=("droid_ft5", "fr3_station_rot6d10"),
        default=None,
        help="explicit semantic contract identity for the loaded checkpoint",
    )
    ap.add_argument("--bind", default="tcp://0.0.0.0:8765",
                    help="tcp://host:port or host:port (default tcp://0.0.0.0:8765)")
    ap.add_argument("--device", default="cuda", help="cuda|cpu")
    ap.add_argument("--chunk", type=int, default=1,
                    help="actions returned per predict; 1 = single action "
                         "(faithful to the old server). Ignored with --temporal-ensemble.")
    ap.add_argument("--temporal-ensemble", type=float, default=None, metavar="COEFF",
                    help="enable ACT temporal ensembling (e.g. 0.01); forces single-action output")
    ap.add_argument("--dry-run", action="store_true",
                    help="serve deterministic fake actions, no model load (no torch needed)")
    ap.add_argument("--self-check", action="store_true",
                    help="run in-process wire/codec round-trip and exit (no network)")
    ap.add_argument("--log-level", default="INFO")
    args = ap.parse_args(argv)

    logging.basicConfig(level=getattr(logging, args.log_level.upper(), logging.INFO),
                        format="%(asctime)s %(levelname)s %(name)s: %(message)s")

    if args.self_check:
        self_check()
        return

    host, port = parse_bind(args.bind)
    backend = build_backend(args)
    checkpoint_identity = (
        f"dry-run://{args.contract_name}" if args.dry_run else str(args.ckpt)
    )
    server = PolicyServer(
        backend,
        contract_name=args.contract_name,
        checkpoint_identity=checkpoint_identity,
    )
    try:
        asyncio.run(_serve(host, port, server))
    except KeyboardInterrupt:
        log.info("shutting down")


if __name__ == "__main__":
    main()
