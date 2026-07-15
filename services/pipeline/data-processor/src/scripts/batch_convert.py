"""Batch stage-1 conversion: raw Image MCAP dir -> H.264 CompressedVideo MCAP dir.

Walks an input tree for ``mcap_0.mcap`` files and converts each (raw
``sensor_msgs/Image`` camera topics -> Foxglove ``CompressedVideo``) in parallel,
mirroring the ``<date>/<uuid>/mcap/mcap_0.mcap`` layout into the output dir.

This is the "hidden middle" of the one-command LeRobot export: the output dir is
normally a temp dir that the caller deletes. Codec defaults to libx264 so it runs
on any ffmpeg (host ffmpeg here lacks libsvtav1/AV1); override with --codec.
"""
import argparse
import sys
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

# Anchor to this script's own location (scripts/../ == src) rather than the caller's cwd,
# so `uv run python src/scripts/batch_convert.py ...` works from any working directory.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from scripts.mcap_converter import MCAPConverter  # noqa: E402

DEFAULT_TOPICS = [
    "/exterior_1/zed_node/rgb/image_rect_color",
    "/exterior_2/zed_node/rgb/image_rect_color",
    "/wrist/zed_node/rgb/image_rect_color",
]


def _convert_one(args: tuple[str, str, list[str], dict]) -> tuple[str, bool, str]:
    src, out, topics, codec = args
    src_p, out_p = Path(src), Path(out)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    try:
        MCAPConverter(src_p, out_p, topics, {"codec_settings": codec}).convert()
        return (src, True, out)
    except Exception as e:  # noqa: BLE001 — one bad bag must not abort the batch
        return (src, False, f"{type(e).__name__}: {e}")


def main() -> None:
    p = argparse.ArgumentParser(description="Batch raw->CompressedVideo MCAP conversion")
    p.add_argument("--input-dir", type=Path, required=True, help="Tree containing raw mcap_0.mcap files")
    p.add_argument("--output-dir", type=Path, required=True, help="Mirror output tree for compressed MCAPs")
    p.add_argument("--camera-topics", nargs="+", default=DEFAULT_TOPICS)
    p.add_argument("--codec", default="libx264", help="ffmpeg video codec (default libx264)")
    p.add_argument("--preset", default="fast")
    p.add_argument("--crf", type=int, default=30)
    p.add_argument("--workers", type=int, default=6)
    p.add_argument("--limit", type=int, default=0, help="Convert at most N episodes (0 = all; for smoke tests)")
    args = p.parse_args()

    srcs = sorted(str(x) for x in args.input_dir.rglob("mcap_0.mcap"))
    if args.limit:
        srcs = srcs[: args.limit]
    if not srcs:
        print(f"[batch_convert] no mcap_0.mcap under {args.input_dir}", file=sys.stderr)
        sys.exit(1)

    codec = {"codec": args.codec, "preset": args.preset, "crf": args.crf,
             "pixel_format": "yuv420p", "gop_size": 2}
    jobs = []
    for src in srcs:
        rel = Path(src).relative_to(args.input_dir)
        jobs.append((src, str(args.output_dir / rel), args.camera_topics, codec))

    print(f"[batch_convert] {len(jobs)} episodes -> {args.output_dir} (codec={args.codec}, workers={args.workers})",
          flush=True)
    ok = fail = 0
    with ProcessPoolExecutor(max_workers=args.workers) as ex:
        for src, success, info in (f.result() for f in as_completed(ex.submit(_convert_one, j) for j in jobs)):
            if success:
                ok += 1
                print(f"[batch_convert] OK   ({ok + fail}/{len(jobs)}) {Path(src).parent.parent.name}", flush=True)
            else:
                fail += 1
                print(f"[batch_convert] FAIL {Path(src).parent.parent.name}: {info}", flush=True)
    print(f"[batch_convert] done: {ok} ok, {fail} failed", flush=True)
    if ok == 0:
        sys.exit(1)


if __name__ == "__main__":
    main()
