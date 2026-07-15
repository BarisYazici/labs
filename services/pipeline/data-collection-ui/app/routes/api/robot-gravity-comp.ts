import { data } from 'react-router'

import type { Route } from './+types/robot-gravity-comp'

export async function action({ context: { DATA_COLLECTION_CLIENT: client } }: Route.ActionArgs) {
  // TODO(openapi): regenerate app/api/data-collection/types.d.ts once the backend
  // exposes /api/v1/robot/* so this call is typed without the `as any` cast.
  // eslint-disable-next-line @typescript-eslint/no-explicit-any
  const result = await (client as any).POST('/api/v1/robot/gravity-comp', {})

  return data(result, { status: result.response.ok ? 200 : 400 })
}
