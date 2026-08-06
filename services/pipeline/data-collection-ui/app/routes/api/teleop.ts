import { data } from 'react-router'

import relayJsonAction from '@/utils/relayJsonAction'

import type { Route } from './+types/teleop'

export async function action({ request, context: { DATA_COLLECTION_URL } }: Route.ActionArgs) {
  const operation = (await request.formData()).get('operation')

  if (operation !== 'stop' && operation !== 'start') throw new Error(`Unknown operation ${operation} in /api/teleop`)

  const response = await fetch(new URL(`/api/v1/teleop/${operation}`, DATA_COLLECTION_URL), { method: 'POST' })

  // The backend now switches the mux source automatically when teleop/inference
  // start — cross-mode starts are silently safe. The only 409 (ControlModeConflict)
  // is raised when a recording is in progress (RECORDING/REVIEWING), since changing
  // teleop state out from under an active/pending recording isn't safe. Replace the
  // backend's wording with a human-readable one, in the same `{error: {detail}}`
  // shape relayJsonAction produces for every other failure.
  if (response.status === 409) {
    return data(
      {
        error: {
          detail:
            operation === 'start'
              ? 'A recording is in progress. Stop or save the recording before changing teleoperation.'
              : 'A recording is in progress. Stop or save the recording before stopping teleoperation.',
        },
      },
      { status: 409 },
    )
  }

  // Every other non-2xx (e.g. the 500 the backend returns when get_ready fails on the
  // coordinator) went out as FastAPI's raw `{detail}` object, which useErrorFeedback —
  // reading `error` as a plain string — silently dropped: the operator pressed Start
  // teleoperation, the backend logged and returned the failure, and the UI said nothing.
  // relayJsonAction rewraps it into the house `{error: {detail}}` shape.
  return relayJsonAction(response)
}
