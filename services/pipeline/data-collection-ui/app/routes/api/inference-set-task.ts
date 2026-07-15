import { data } from 'react-router'

import type { Route } from './+types/inference-set-task'

export async function action({ request, context: { DATA_COLLECTION_CLIENT: client } }: Route.ActionArgs) {
  const task = (await request.formData()).get('task')

  if (typeof task !== 'string') {
    throw new Error('Missing task in /api/inference-set-task')
  }

  // TODO(openapi): regenerate app/api/data-collection/types.d.ts once the backend exposes
  // /api/v1/inference/* so this call is typed without the `as any` cast.
  // eslint-disable-next-line @typescript-eslint/no-explicit-any
  const result = await (client as any).POST('/api/v1/inference/set-task', {
    params: { query: { task } },
  })

  return data(result, { status: result.response.ok ? 200 : 400 })
}
