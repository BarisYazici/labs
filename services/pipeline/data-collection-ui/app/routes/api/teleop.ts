import { data } from 'react-router'

import type { Route } from './+types/teleop'

export async function action({ request, context: { DATA_COLLECTION_CLIENT: client } }: Route.ActionArgs) {
  const operation = (await request.formData()).get('operation')

  if (operation !== 'stop' && operation !== 'start') throw new Error(`Unknown operation ${operation} in /api/teleop`)

  const result = await client.POST(`/api/v1/teleop/${operation}`)

  // The backend now switches the mux source automatically when teleop/inference
  // start — cross-mode starts are silently safe. The only 409 (ControlModeConflict)
  // is raised when a recording is in progress (RECORDING/REVIEWING), since changing
  // teleop state out from under an active/pending recording isn't safe. Surface that
  // as a plain, human-readable error the shared TeleoperationActions fetcher already
  // knows how to toast (see useErrorFeedback).
  if (result.response.status === 409) {
    return data(
      {
        error:
          operation === 'start'
            ? 'A recording is in progress. Stop or save the recording before changing teleoperation.'
            : 'A recording is in progress. Stop or save the recording before stopping teleoperation.',
      },
      { status: 409 },
    )
  }

  return data(result, { status: result.response.status })
}
