export type InferenceTarget = {
  name: string
  endpoint: string
  type: 'remote' | 'local'
  /** Best-effort per-target reachability from the backend config response; null/undefined = unknown. */
  reachable?: boolean | null
}
