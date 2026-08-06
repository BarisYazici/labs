# Data Collection Service

Collects robotic teleoperation and demonstration data by coordinating ROS 2 nodes for devices, the operator UI, and the downstream data-recorder/processing pipeline.

## Overview

The service exposes a FastAPI control plane that keeps human-operated teleop sessions, robot actuators, and observer sensors in sync. It owns the canonical episode metadata in Postgres, loads task definitions from YAML configuration, proxies start/stop commands to the Data Recorder service, and keeps device health up to date for UI consumption.

### Runtime Responsibilities

1. **Lifecycle orchestration**: `RecordingStateMachine` manages the IDLE → RECORDING → REVIEWING flow, while `FrankaWorkflowStateMachine` manages the IDLE → READY → SYNCING → FOLLOWING teleoperation flow. Both guard transitions made through the REST API.
2. **Episode management**: `EpisodeService` talks to Postgres, the metadata repo, and the Data Recorder HTTP API to create, stop, save, discard, and label episodes.
3. **Device health tracking**: `DeviceMonitor` mirrors the station configuration into the DB and continuously inspects ROS topics to mark devices ONLINE/OFFLINE/UNKNOWN.
4. **Operator and task APIs**: Task, device, teleop, operator, and camera handlers expose read endpoints for the web UI and other services. Tasks are loaded from YAML configuration files.
5. **Configuration fan-out**: Station- and project-level settings are loaded once at startup and injected into services via the `dependencies.py` wiring.

### Architecture

- **FastAPI application** (`src/main.py`): Creates the app with a lifespan hook that blocks on database readiness, initializes rclpy, launches the `DeviceMonitor`, wires CORS, and mounts routers from `handlers/`.
- **State machines** (`src/state_machine/`): `RecordingStateMachine` manages episode recording lifecycle; `FrankaWorkflowStateMachine` (extending `BaseWorkflowStateMachine`) manages the teleoperation workflow. Both are backed by `python-statemachine` and log every transition.
- **Device monitor daemon** (`src/services/device_monitor.py`): Background thread that mirrors configured teleop robots and observer devices into the DB, polls ROS topics, and reinitializes its node when contexts become invalid instead of crashing.
- **Service layer** (`src/services/`): `EpisodeService`, `TaskService`, `DeviceService`, and peers combine repositories, the state machine, and Data Recorder RPCs to implement business logic.
- **Repositories** (`src/repos/`): Typed adapters for Postgres entities plus HTTP clients such as `DataRecorderRepo`.
- **Handlers** (`src/handlers/`): FastAPI routers that expose health/auth endpoints along with episode, task, teleop, device, operator, camera, and system operations.

### Configuration

All configuration is loaded from `deployments/<station>/config_data_collection.yml` (mounted to `/workspace/config_data_collection.yml`). See [Deployment README](../../../deployments/README.md).

**`data_collection` section** — service settings:

- `url`: Host/port FastAPI binds to (default `0.0.0.0:3001`).
- `database_url`: SQLAlchemy PostgreSQL connection string.
- `device_status_poll_interval_sec`: Polling interval for the device monitor.

**`data_recorder` section** — client connection to the data-recorder service:

- `url`: Base URL of the data-recorder REST API (default `http://localhost:3002`).
- `request_timeout`: HTTP request timeout in seconds.

See [Deployment README](../../../deployments/README.md).

## Platform registry

Every deployment declares its **arms** through `embodiment.teleop_robots` in
`config_station.yml` — the same entries that already back the controller-coordinator
clients, not a separate list. `services/platform_registry.py::build_platform_registry`
derives one `ArmUnit` per distinct namespace among `teleop_robots` entries whose
`follower_device` is `franka_fr3`, and every ROS surface name for that arm
(`coordinator_namespace`, `mux_node`, `state_topic`, `mux_status_topic`) by naming
convention from the namespace alone — there is no separate per-arm config block.

**A missing or empty `embodiment.teleop_robots` is a fatal configuration error**
(`RegistryConfigError`), not an optional feature falling back to zero arms — every
deployment has at least one arm, so an empty list means the config is broken, not that
the station has no robot.

Non-arm units come from the optional `embodiment.platform` block:

```yaml
embodiment:
  platform:
    spine: true       # this deployment has a lift spine (franka-spine)
    base: true         # this deployment has a mobile base (TMR)
    inference: false   # this deployment has no franka-policy container
```

- `platform.spine` / `platform.base` (bool, default `false` when the whole `platform`
  block is omitted) control whether `PlatformStatus.spine` / `.base` are ever populated
  (`null` when absent, never a spawned-but-fake status).
- `platform.inference` (bool, **default `true`** when the `platform` block is omitted —
  `fr3_droid` needs no config change to keep inference enabled) is read once at startup
  by `routers.include_routers(app, inference_enabled=...)`. When `false`, the inference
  router is **not mounted at all**: every `/api/v1/inference/*` path 404s and no
  `InferenceService` is ever constructed. This is the real gate — the UI hiding the
  `INFERENCE` nav item (`showInferenceNav`, see the UI README) is a cosmetic
  consequence of the same flag, not an independent check.

### `GET /api/v1/platform`

Returns `PlatformStatus`: `arms` (a dict keyed by arm name), `spine` and `base`
(each `null` if not declared), `inference_enabled`. **Per-unit fail-loud contract:**
this endpoint never fails outright because one unit's ROS surface is unreachable —
that unit's own `error` field explains why, and every other unit's status is still
reported. A `503` here means something more fundamental: the platform's ROS node
itself isn't connected yet, so *no* per-unit client exists to read anything from
(`get_platform_service_or_503`).

### Per-unit actions

All return `UnitActionResponse` (`status: "success" | "error"`, `unit`, `message`,
`steps: [{step, ok, detail}]` — the ordered trace of the underlying sequence, stopping
at the first failed step):

| Method | Path | Effect |
|---|---|---|
| `POST` | `/api/v1/arms/{name}/engage` | Drive one arm to `FOLLOWING` and select the VR mux source. Idempotent — an arm already `FOLLOWING` on `vr` short-circuits to a no-op success. |
| `POST` | `/api/v1/arms/{name}/stop` | Call the arm's `controller_coordinator/stop`. |
| `POST` | `/api/v1/arms/{name}/fault-reset` | `stop` -> `get_ready` -> `start_operating` -> select `vr`; clears a latched `FAULT_HOLD` (which is invisible at the coordinator-state level, so this never short-circuits — the full cycle always runs). |
| `POST` | `/api/v1/spine/switch-on` | Call the spine's `switch_on` service. 404s (`SpineNotDeclaredError`) if this deployment declares no spine. |
| `POST` | `/api/v1/spine/fault-reset` | `fault_reset` -> `switch_on` -> `get_state` confirmation. 404s under the same condition as switch-on. |

An unknown arm name 404s (`UnknownUnitError`) on every arm route.

**Engage sequencing.** `engage_arm` reads the coordinator state before deciding what to
run. **An `UNKNOWN` coordinator state is treated as an error, not retried blind**: the
coordinator rejects `get_ready` from any state other than `IDLE`, so running the
sequence without a readable state risks driving it through a spurious rejected step
and reporting the wrong cause. Each arm's whole read-state-then-run-sequence span is
held under that arm's own lock (one lock per declared arm, not a single global one) so
a second concurrent engage/stop/fault-reset for the *same* arm can't interleave and
read a stale, mid-transition state — left and right never block on each other. The
spine has exactly one lock for the same reason, collapsed to one unit.

### Robot recovery, arm-aware

`POST /api/v1/robot/{recover,gravity-comp}` (pre-existing, `fr3_droid`-era endpoints)
now take an optional `?arm=<name>` query parameter
(`handlers/robot.py::resolve_arm_namespace`). On a deployment with exactly one declared
arm it is optional and resolves to that arm (so `fr3_droid`'s parameterless buttons/
scripts keep working unmodified). Once more than one arm is declared, **`?arm=` becomes
mandatory** — recovering an unnamed "the robot" on a multi-arm rig would silently
address the wrong one, so an omitted `arm` on a multi-arm deployment 404s instead of
guessing.
