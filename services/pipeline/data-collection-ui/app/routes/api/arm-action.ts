import { data } from 'react-router'

import type { Route } from './+types/arm-action'

const ACTIONS = ['engage', 'stop', 'fault-reset'] as const

export async function action({ request, context: { DATA_COLLECTION_URL } }: Route.ActionArgs) {
  const form = await request.formData()
  const arm = String(form.get('arm') ?? '')
  const op = String(form.get('action') ?? '')
  if (!arm) throw new Error('arm is required in /api/arm-action')
  if (!(ACTIONS as readonly string[]).includes(op)) throw new Error(`Unknown arm action ${op}`)

  const response = await fetch(new URL(`/api/v1/arms/${encodeURIComponent(arm)}/${op}`, DATA_COLLECTION_URL), {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
  })
  return data(await response.json(), { status: response.status })
}
