import { data } from 'react-router'

import type { Route } from './+types/record-stop'

export async function action({ context: { DATA_COLLECTION_CLIENT: client } }: Route.ActionArgs) {
  const result = await client.POST('/api/v1/recording/stop', {})
  return data(result, { status: result.response.status })
}
