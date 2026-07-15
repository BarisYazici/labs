export type ParsedEndpoint = {
  protocol: string
  host: string
  port: string
}

/**
 * Parse a network endpoint like "ws://gpu-host:8765" into protocol/host/port
 * for display. Returns null for non-network endpoints (e.g. the local "fake"
 * transport) or anything unparseable. Default ports mirror the backend's
 * services/reachability.py parse_endpoint: wss -> 443, everything else -> 80.
 */
export default function parseEndpoint(endpoint: string): ParsedEndpoint | null {
  if (!endpoint.includes('://')) return null
  try {
    const url = new URL(endpoint)
    const protocol = url.protocol.replace(/:$/, '')
    if (!url.hostname) return null
    return {
      protocol,
      host: url.hostname,
      port: url.port || (protocol === 'wss' ? '443' : '80'),
    }
  } catch {
    return null
  }
}
