import { data } from 'react-router'

import type { Route } from './+types/inference-set-task'

export async function action({ request, context: { DATA_COLLECTION_CLIENT: client } }: Route.ActionArgs) {
  const task = (await request.formData()).get('task')

  if (typeof task !== 'string') {
    throw new Error('Missing task in /api/inference-set-task')
  }

  const result = await client.POST('/api/v1/inference/set-task', {
    params: { query: { task } },
  })

  return data(result, { status: result.response.ok ? 200 : 400 })
}
