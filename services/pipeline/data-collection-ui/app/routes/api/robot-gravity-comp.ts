import { data } from 'react-router'

import type { Route } from './+types/robot-gravity-comp'

export async function action({ request, context: { DATA_COLLECTION_CLIENT: client } }: Route.ActionArgs) {
  // `arm` is optional: a single-arm deployment (fr3_droid) posts nothing and the
  // backend's resolve_arm_namespace() picks the only declared arm, keeping this
  // request byte-identical to today's. A multi-arm rig must name the arm.
  const arm = String((await request.formData()).get('arm') ?? '')
  const params = arm ? { query: { arm } } : {}

  // TODO(openapi): regenerate app/api/data-collection/types.d.ts once the backend
  // exposes /api/v1/robot/* so this call is typed without the `as any` cast.
  // eslint-disable-next-line @typescript-eslint/no-explicit-any
  const result = await (client as any).POST('/api/v1/robot/gravity-comp', { params })

  return data(result, { status: result.response.ok ? 200 : 400 })
}
