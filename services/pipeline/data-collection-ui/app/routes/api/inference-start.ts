import { data } from 'react-router'

import type { Route } from './+types/inference-start'

export async function action({ request, context: { DATA_COLLECTION_CLIENT: client } }: Route.ActionArgs) {
  const formData = await request.formData()
  const target = formData.get('target')
  const task = formData.get('task')

  if (typeof target !== 'string' || target.length === 0) {
    throw new Error('Missing target in /api/inference-start')
  }

  // TODO(openapi): regenerate app/api/data-collection/types.d.ts once the backend exposes
  // /api/v1/inference/* so this call is typed without the `as any` cast.
  // eslint-disable-next-line @typescript-eslint/no-explicit-any
  const result = await (client as any).POST('/api/v1/inference/start', {
    params: { query: { target, task: typeof task === 'string' ? task : '' } },
  })

  return data(result, { status: result.response.ok ? 200 : 400 })
}
