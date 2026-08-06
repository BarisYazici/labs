# Franka Data Collection UI

A React web interface for controlling robotics data collection operations, providing real-time
device monitoring, teleoperation capabilities and episode management.

## Overview

Franka Data Collection UI provides a web interface built with React 19, React Router 7, TypeScript,
and Tailwind CSS. It enables episode management (create, record, replay, delete), interactive teleoperation, real-time device monitoring, live camera streaming, and task selection.

### Runtime Responsibilities

1. **Server-side rendering**: Express.js server renders React components on the server for fast initial page loads.
2. **API client injection**: Creates typed `openapi-fetch` client per request and injects it via React Router context (`server/app.ts`).
3. **Session management**: Encrypted HTTP-only cookies track the active episode ID, auto-validated against the backend on each request.
4. **Backend proxying**: All API calls route through SSR loaders/actions to the data-collection service (default port 3001).
5. **WebSocket streaming**: Client-side WebSocket connections to data-collection service for live camera feeds.

### Architecture

- **Express.js server** (`server.js`): Entry point with compression, static file serving, and Vite middleware (dev) or pre-built SSR handler (prod).
- **React Router app** (`server/app.ts`): Creates request handler, resolves backend URL, and injects API client into route context.
- **Route loaders/actions** (`app/routes/`): Server-side data fetching and mutations via injected API client.
- **Components** (`app/components/`): Modular UI components for teleoperation, episodes, device status, and camera streaming.
- **Sessions** (`app/sessions/`): Cookie-based episode tracking with backend validation.

### Configuration

All configuration is loaded from `deployments/<station>/config_data_collection.yml` (mounted to `/workspace/config_data_collection.yml`). The `data_collection.url` field determines which port the UI connects to. See [Deployment README](../../../deployments/README.md).

The following environment variables can be set under the `data-collection-ui` service in `docker-compose.dev.yml` if needed:

- `PORT`: Server listen port (default `4000`)
- `NODE_ENV`: `development` enables Vite HMR, `production` serves pre-built assets

### Regenerating API Types

The typed API client uses `app/api/data-collection/types.d.ts`, which is auto-generated from the data-collection service's OpenAPI spec using [openapi-typescript](https://openapi-ts.dev/).

> **Canonical generation runs against the `fr3_droid` config — always.** This one UI
> codebase serves every deployment, but the backend's OpenAPI schema is
> *deployment-dependent*: `embodiment.platform.inference: false` makes
> `routers.include_routers` skip the inference router entirely, so a schema taken from an
> `fr3_mobile_duo` backend has no `/api/v1/inference/*` paths and no `Inference*` schemas
> at all. Generating from it breaks `npm run typecheck` for every `app/routes/inference/*`
> and `app/routes/api/inference-*.ts` file, which is exactly what happened once already.
> `fr3_droid`'s schema is the **superset** — it declares no `platform` block, so every
> router mounts. Generate from that and both deployments typecheck.

To regenerate after backend API changes, dump the schema from the app object built with
the `fr3_droid` station config (no database, no ROS, no running stack needed — the
schema is a property of the mounted routers, and the `docker run` is throwaway):

```bash
# from the repo root
docker run --rm --network none \
  -v "$PWD/services/pipeline/data-collection/src:/workspace/src:ro" \
  -v "$PWD/deployments/fr3_droid/config_station.yml:/workspace/config_station.yml:ro" \
  registry.localhost/labs/data-collection:latest \
  bash -lc 'uv run --frozen python -c "import json,main; print(json.dumps(main.app.openapi(), indent=2))" 2>/dev/null' \
  > /tmp/openapi-droid.json

cd services/pipeline/data-collection-ui
npx openapi-typescript /tmp/openapi-droid.json -o app/api/data-collection/types.d.ts
npm run typecheck   # the acceptance check: it must be green
```

Sanity-check the result before committing: `/tmp/openapi-droid.json` must contain all five
`/api/v1/inference/*` paths. If it doesn't, the mounted `config_station.yml` was the wrong
deployment's. (Equivalent, if you have an `fr3_droid` backend actually running: point
`openapi-typescript` at its `http://<host>:3001/openapi.json`.)

`app/api/data-collection/platform.ts` is a **hand-written mirror** of the backend's
`models/platform.py` (`ArmStatus`, `SpineStatus`, `BaseStatus`, `PlatformStatus`), kept
manually in sync rather than importing from the regenerated `types.d.ts` — it exists so the
platform-registry types are available before/without a live backend to regenerate against
(`fetchPlatform` and `EMPTY_PLATFORM` live there too). When you regenerate `types.d.ts`, diff
the platform-related schemas against `platform.ts` by hand and update it if a field was added,
renamed, or its nullability changed; a mismatch will not necessarily fail typecheck since the
two are structurally similar but not the same type.

### Tests

`npm test` runs the Vitest unit suite (`app/**/*.test.ts`) — pure-function tests only, no
component/DOM tests exist yet; 52 tests pass on `feat/fr3-mobile-duo` as of this writing.
Also available: `npm run typecheck` (`react-router typegen && tsc -b`), `npm run lint`
(ESLint) and `npm run build`. All four are green. If `typecheck` ever fails across
`app/routes/inference/*` and `app/routes/api/inference-*.ts` at once, the cause is almost
certainly a `types.d.ts` regenerated against an inference-disabled backend — see
"Regenerating API Types" above, and regenerate from the `fr3_droid` config.

`npm run format` (Prettier) is **not** clean on this branch and never has been; it is not
part of the `fr3_droid` regression gate (`scripts/verify_fr3_droid_unchanged.sh`), which
runs typecheck, lint and the unit tests. Format new files, don't reformat old ones.

### Registry-driven header and nav

`Header` (mounted on every route) renders one chip + one availability dot per declared unit —
arms, plus spine/base when present — from `healthChips(platform)`
(`app/utils/platform.ts`): the chip's tone/value reflect *what* the unit reports (state,
mux source), while the dot is a separate reachability signal (`arm.error === null`, not the
chip's tone). `Header` reads the tab's single shared platform poller
(`PlatformProvider` in `root.tsx`, `usePlatform(2000ms)` — see "Platform polling" below).
The `INFERENCE` nav item is gated the same
way: `showInferenceNav(platform)` reads `platform.inference_enabled`
(`embodiment.platform.inference` from the backend) — cosmetic on top of the backend actually
unmounting the inference router (see the data-collection README). `EMPTY_PLATFORM` — the value
used whenever the platform fetch fails or hasn't returned — sets `inference_enabled: false`
deliberately: a nav item flickering in on a rig whose backend doesn't mount
`/api/v1/inference/*` leads to a dead page, so this fails closed.

### Platform polling

There is **one** `/api/platform` poller per tab. `PlatformProvider`
(`app/api/polling/PlatformProvider.tsx`) is mounted in `root.tsx`'s `Layout`, runs
`usePlatform(2000ms)` once — seeded from the root loader's own platform fetch so the first
server-rendered paint already carries correct chips — and publishes the result through
context; `Header` and the COLLECT route's Platform panel both call `usePlatformContext()`.
2000 ms rather than 1000: on COLLECT this coexists with `usePollLoader(500)` route
revalidation against the same backend that is driving the arms, and this UI has a
documented lag incident behind it.

### Persistent operator notices

Two conditions on COLLECT are rendered as persistent lines (`StatusNotice`), never toasts,
because they describe a state that outlives a toast — an operator who looks away must still
be able to find out why nothing is moving. Their models are pure functions in
`app/utils/statusNotices.ts`:

- **Control unavailable** (top of the page, by the Platform panel) — `control_mode_available`
  is false. Shows the backend's `control_mode_message` verbatim: the sticky "startup idle
  reset unconfirmed" state and mixed-mux states are only explained there.
- **Workflow stopped** (in the Controls container, right above the teleop buttons) —
  `workflow_stop_reason` is set, i.e. a controller coordinator dropped and took the whole
  workflow (recording included) down with it. See the data-collection README.

Both read this route's own loader, which revalidates every 500 ms, rather than root's,
which only runs on navigation.

### Platform panel

The COLLECT route's Platform panel (`app/components/PlatformPanel`) renders when
`showPlatformPanel(platform)` is true (more than one arm, or a spine, or a base declared — i.e.
whenever there is something beyond `fr3_droid`'s single-arm case to show). One `ArmCard` per
declared arm carries its own **Engage** / **Stop** / **Fault-Reset** buttons plus a per-arm
`RobotRecovery` (**Gravity comp** / **Recover**, `?arm=`-aware); a `SpineCard` and `BaseCard`
render when those units are declared. `EngageAll` runs its per-arm calls sequentially so one
arm's failure is attributed to that arm's own result, not the whole batch. The panel reads the
same shared poller `Header` does (see "Platform polling" above), so COLLECT makes no more
platform requests than any other page.

An arm card's **Engage** is disabled in exactly two cases: an `UNKNOWN` coordinator state
(the backend refuses to run the sequence blind) and a `FOLLOWING` arm whose mux source is
already `vr` (the one genuine no-op). Everything else — including `FOLLOWING` with the mux
on `idle`, which is precisely what a backend restart leaves behind, since the startup reset
forces every mux to idle while the coordinators keep following — stays enabled, because the
backend's `engage_arm` handles it by appending only the `select_vr` step it still needs.

### `SystemStatus` device sections

`SystemStatus` omits a device-type section (Cameras / Teleop / Robots) entirely when that
section's device list is empty (`visibleDeviceSections`, `app/utils/shapeDevices.ts`) rather
than rendering the heading over an empty grid. This matters on a camera-less rig like
`fr3_mobile_duo`: `config_station.yml` declares no camera `observer_devices`, so a bare
`Cameras` heading with nothing under it would otherwise read as an outage rather than "this
station simply has none." A device that is merely `OFFLINE` (present in the list, just not
reporting) still renders — only a genuinely empty section is dropped.