import { data } from 'react-router'

/**
 * Turn a raw `fetch()` Response from a platform-service JSON endpoint into a
 * react-router `data()` result.
 *
 * FastAPI's non-2xx bodies are `{detail: string}` with no `status` field of their
 * own — unlike a handled 2xx `UnitActionResponse` (`{status, unit, message,
 * steps}`), there is nothing in a raw error body for the UI to key an error
 * detection off. Rewrap non-2xx responses into `{error: {detail}}`, the shape
 * `actionErrorMessage` (app/utils/platform.ts) and RobotRecovery already read. A
 * 2xx body passes through untouched.
 */
export default async function relayJsonAction(response: Response) {
  const body: unknown = await response.json().catch(() => null)

  if (!response.ok) {
    const detail =
      body !== null && typeof body === 'object' && typeof (body as { detail?: unknown }).detail === 'string'
        ? (body as { detail: string }).detail
        : `Request failed (${response.status})`
    return data({ error: { detail } }, { status: response.status })
  }

  return data(body, { status: response.status })
}
