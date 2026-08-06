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

The typed API client uses `app/api/data-collection/types.d.ts`, which is auto-generated from the data-collection service's OpenAPI spec using [openapi-typescript](https://openapi-ts.dev/). To regenerate it after backend API changes:

1. Make sure the `data-collection` and `data-collection-ui` containers are running.
2. Run `openapi-typescript` inside the UI container:

   ```bash
   docker exec data-collection-ui npx openapi-typescript http://localhost:3001/openapi.json -o /app/app/api/data-collection/types.d.ts
   ```

3. Copy the generated file to the host:

   ```bash
   docker cp data-collection-ui:/app/app/api/data-collection/types.d.ts services/pipeline/data-collection-ui/app/api/data-collection/types.d.ts
   ```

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
component/DOM tests exist yet; 40 tests pass on `feat/fr3-mobile-duo` as of this writing.
Also available: `npm run typecheck` (`react-router typegen && tsc -b`) and `npm run lint`
(ESLint). `npm run lint` is clean; **`npm run typecheck` currently fails** on
`feat/fr3-mobile-duo` — `types.d.ts` was regenerated against the `fr3_mobile_duo` backend
(`inference_enabled: false`, so it has no `Inference*` schemas; see the data-collection README
and Task 17's gate) and this UI codebase is shared with `fr3_droid`, whose `app/routes/inference/`
and `app/routes/api/inference-*.ts` still reference those now-missing fields. Pre-existing as of
this writing, not introduced by this documentation change; needs its own follow-up (either a
generated-type union across both backends, or a manual escape hatch for the inference routes).

### Registry-driven header and nav

`Header` (mounted on every route) renders one chip + one availability dot per declared unit —
arms, plus spine/base when present — from `healthChips(platform)`
(`app/utils/platform.ts`): the chip's tone/value reflect *what* the unit reports (state,
mux source), while the dot is a separate reachability signal (`arm.error === null`, not the
chip's tone). `Header` polls `/api/platform` independently via `usePlatform(2000ms)`
(`app/api/polling/usePlatform.ts`), seeded from the root loader's own platform fetch so the
header renders correct data on the very first paint. The `INFERENCE` nav item is gated the same
way: `showInferenceNav(platform)` reads `platform.inference_enabled`
(`embodiment.platform.inference` from the backend) — cosmetic on top of the backend actually
unmounting the inference router (see the data-collection README).

### Platform panel

The COLLECT route's Platform panel (`app/components/PlatformPanel`) renders when
`showPlatformPanel(platform)` is true (more than one arm, or a spine, or a base declared — i.e.
whenever there is something beyond `fr3_droid`'s single-arm case to show). One `ArmCard` per
declared arm carries its own **Engage** / **Stop** / **Fault-Reset** buttons plus a per-arm
`RobotRecovery` (**Gravity comp** / **Recover**, `?arm=`-aware); a `SpineCard` and `BaseCard`
render when those units are declared. `EngageAll` runs its per-arm calls sequentially so one
arm's failure is attributed to that arm's own result, not the whole batch. The COLLECT route's
own polling for the panel runs at the same `usePlatform(2000ms)` cadence as `Header`'s — the two
are independent pollers, not a shared one, so the aggregate request rate on COLLECT is roughly
double that of pages without a panel; this is a known, accepted minor (a shared `PlatformProvider`
would dedupe it, not yet built).

### `SystemStatus` device sections

`SystemStatus` omits a device-type section (Cameras / Teleop / Robots) entirely when that
section's device list is empty (`visibleDeviceSections`, `app/utils/shapeDevices.ts`) rather
than rendering the heading over an empty grid. This matters on a camera-less rig like
`fr3_mobile_duo`: `config_station.yml` declares no camera `observer_devices`, so a bare
`Cameras` heading with nothing under it would otherwise read as an outage rather than "this
station simply has none." A device that is merely `OFFLINE` (present in the list, just not
reporting) still renders — only a genuinely empty section is dropped.