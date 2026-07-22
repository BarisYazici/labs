import { data } from 'react-router'

import type { Route } from './+types/inference-stop'

export async function action({ context: { DATA_COLLECTION_CLIENT: client } }: Route.ActionArgs) {
  const result = await client.POST('/api/v1/inference/stop')

  return data(result, { status: result.response.ok ? 200 : 400 })
}
