// Hand-written mirror of `models/platform.py`. `types.d.ts` is regenerated from the live
// OpenAPI schema (see README); until that regeneration runs against a live backend, this
// file is the contract — Task 17's e2e gate diffs it against the running service.

export type ArmStatus = {
  name: string
  coordinator_state: string
  mux_source: string
  mux_status: string | null
  error: string | null
}

export type SpineStatus = {
  state: string
  position_mm: number | null
  error_code: string | null
  error_description: string | null
  ros_reachable: boolean
  error: string | null
}

export type BaseStatus = {
  alive: boolean
  last_twist_age_s: number | null
  last_odom_age_s: number | null
  error: string | null
}

export type PlatformStatus = {
  arms: Record<string, ArmStatus>
  spine: SpineStatus | null
  base: BaseStatus | null
  inference_enabled: boolean
}

/**
 * The platform state to show when the backend has not answered (yet).
 *
 * `inference_enabled: false` is a fail-closed default, not a neutral one: this value is
 * used whenever `/api/v1/platform` fails or has not returned, and defaulting it to `true`
 * makes an INFERENCE nav item flicker into the header on `fr3_mobile_duo` — a rig whose
 * backend does not even mount `/api/v1/inference/*`, so the tab leads to a dead page.
 * The nav item appearing one poll late on `fr3_droid` is the cheaper of the two errors.
 */
export const EMPTY_PLATFORM: PlatformStatus = { arms: {}, spine: null, base: null, inference_enabled: false }

export async function fetchPlatform(baseUrl: URL): Promise<PlatformStatus> {
  const response = await fetch(new URL('/api/v1/platform', baseUrl), { signal: AbortSignal.timeout(5_000) })
  if (!response.ok) throw new Error(`GET /api/v1/platform failed: ${response.status}`)
  return (await response.json()) as PlatformStatus
}
