import usePollLoader from '@/api/polling/usePollLoader'
import Container from '@/components/Container'
import InferenceControl from '@/components/InferenceControl'
import type { InferenceTarget } from '@/components/InferenceControl/types'

import type { Route } from './+types/index'
import TargetRow from './TargetRow'

export function meta() {
  return [
    { title: 'Franka Data Collection -- Inference' },
    { name: 'description', content: 'Control policy inference and monitor inference workstations.' },
  ]
}

export async function loader({ context: { DATA_COLLECTION_CLIENT: client } }: Route.LoaderArgs) {
  // Inference status + config — degrade gracefully if the inference backend is
  // unavailable so the page still renders (empty registry, server unreachable).
  // TODO(openapi): regenerate app/api/data-collection/types.d.ts once the backend exposes
  // /api/v1/inference/* so these calls are typed without the `as any` cast.
  let inferenceActive = false
  let inferenceTarget: string | null = null
  let currentTask: string | null = null
  let serverReachable = false
  let inferenceLastMessage: string | null = null
  let inferenceTargets: InferenceTarget[] = []

  try {
    const [statusResult, configResult] = await Promise.all([
      // eslint-disable-next-line @typescript-eslint/no-explicit-any
      (client as any).GET('/api/v1/inference/status'),
      // eslint-disable-next-line @typescript-eslint/no-explicit-any
      (client as any).GET('/api/v1/inference/config'),
    ])

    const inferenceStatus = statusResult?.data as
      | {
          is_active: boolean
          current_target: string | null
          current_task: string | null
          server_reachable: boolean
          last_message: string | null
        }
      | undefined
    const inferenceConfig = configResult?.data as { default_target: string; targets: InferenceTarget[] } | undefined

    if (inferenceStatus) {
      inferenceActive = inferenceStatus.is_active
      inferenceTarget = inferenceStatus.current_target ?? inferenceConfig?.default_target ?? null
      currentTask = inferenceStatus.current_task
      serverReachable = inferenceStatus.server_reachable
      inferenceLastMessage = inferenceStatus.last_message
    }

    if (inferenceConfig) {
      inferenceTargets = inferenceConfig.targets ?? []
      if (!inferenceTarget) inferenceTarget = inferenceConfig.default_target ?? null
    }
  } catch (error) {
    console.error('Inference backend unavailable', error)
  }

  return {
    inferenceActive,
    inferenceTarget,
    currentTask,
    serverReachable,
    inferenceLastMessage,
    inferenceTargets,
  }
}

export default function Inference({
  loaderData: { inferenceActive, inferenceTarget, currentTask, serverReachable, inferenceLastMessage, inferenceTargets },
}: Route.ComponentProps) {
  usePollLoader()

  return (
    <main className='screen:gap-5 screen:p-5 flex h-full min-h-0 w-full flex-col gap-3 p-3'>
      <Container className='shrink-0' spacing='compact' title='Inference'>
        <InferenceControl
          inferenceActive={inferenceActive}
          inferenceTarget={inferenceTarget}
          currentTask={currentTask}
          serverReachable={serverReachable}
          lastMessage={inferenceLastMessage}
          availableTargets={inferenceTargets}
        />
      </Container>
      <Container className='shrink-0' spacing='compact' title='Workstations'>
        {inferenceTargets.length === 0 ? (
          <p className='text text-adriatic-200'>
            No inference targets configured (backend unreachable or empty registry).
          </p>
        ) : (
          <div className='flex w-full flex-col gap-2'>
            {inferenceTargets.map((target) => (
              <TargetRow key={target.name} target={target} />
            ))}
          </div>
        )}
      </Container>
    </main>
  )
}
