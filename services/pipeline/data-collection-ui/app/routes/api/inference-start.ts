import { data } from 'react-router'

import type { Route } from './+types/inference-start'

export async function action({ request, context: { DATA_COLLECTION_CLIENT: client } }: Route.ActionArgs) {
  const formData = await request.formData()
  const target = formData.get('target')
  const task = formData.get('task')

  if (typeof target !== 'string' || target.length === 0) {
    throw new Error('Missing target in /api/inference-start')
  }

  const result = await client.POST('/api/v1/inference/start', {
    params: { query: { target, task: typeof task === 'string' ? task : '' } },
  })

  // The backend now switches the mux source automatically when teleop/inference
  // start — a cross-mode start (e.g. starting inference while teleop is active)
  // is silently safe. The only 409 (ControlModeConflict) is raised when a
  // recording is in progress (RECORDING/REVIEWING). Surface that in the shape
  // InferenceControl already reads for inline errors (fetcher.data.error.detail).
  if (result.response.status === 409) {
    return data(
      {
        error: {
          detail: 'A recording is in progress. Stop or save the recording before starting inference.',
        },
      },
      { status: 409 },
    )
  }

  return data(result, { status: result.response.status })
}
