import { data } from 'react-router'

import type { components } from '@/api/data-collection/types'

import type { Route } from './+types/control-mode'

type ControlMode = components['schemas']['ControlMode']

export async function action({ request, context: { DATA_COLLECTION_CLIENT: client } }: Route.ActionArgs) {
  const mode = (await request.formData()).get('mode')
  if (mode !== 'IDLE' && mode !== 'TELEOP' && mode !== 'INFERENCE') {
    throw new Error(`Unknown control mode ${mode}`)
  }

  const result = await client.POST('/api/v1/control-mode', {
    body: { mode: mode as ControlMode },
  })
  return data(result, { status: result.response.status })
}
