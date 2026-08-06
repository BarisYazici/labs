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

export const EMPTY_PLATFORM: PlatformStatus = { arms: {}, spine: null, base: null, inference_enabled: true }

export async function fetchPlatform(baseUrl: URL): Promise<PlatformStatus> {
  const response = await fetch(new URL('/api/v1/platform', baseUrl), { signal: AbortSignal.timeout(5_000) })
  if (!response.ok) throw new Error(`GET /api/v1/platform failed: ${response.status}`)
  return (await response.json()) as PlatformStatus
}
