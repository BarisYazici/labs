import usePollLoader from '@/api/polling/usePollLoader'
import Container from '@/components/Container'
import InferenceControl from '@/components/InferenceControl'
import type { InferenceTarget } from '@/components/InferenceControl/types'
import RobotRecovery from '@/components/RobotRecovery'
import SystemStatus from '@/components/SystemStatus'
import shapeDevices, { type ShapedCamera, type ShapedDevice } from '@/utils/shapeDevices'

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
  let inferenceActive = false
  let inferenceTarget: string | null = null
  let currentTask: string | null = null
  let serverReachable = false
  let inferenceLastMessage: string | null = null
  let inferenceTargets: InferenceTarget[] = []
  let healthAvailable = false
  let workflowState: string | null = null
  let controlMode: 'IDLE' | 'TELEOP' | 'INFERENCE' = 'IDLE'
  let cameras: ShapedCamera[] = []
  let teleop: ShapedDevice[] = []
  let robots: ShapedDevice[] = []

  const inferenceRequests = Promise.all([
    client.GET('/api/v1/inference/status'),
    client.GET('/api/v1/inference/config'),
  ])
  const healthRequests = Promise.all([client.GET('/api/v1/devices'), client.GET('/api/v1/system/info')])

  try {
    const [statusResult, configResult] = await inferenceRequests
    const inferenceStatus = statusResult.data
    const inferenceConfig = configResult.data

    if (inferenceStatus) {
      inferenceActive = inferenceStatus.is_active
      inferenceTarget = inferenceStatus.current_target ?? inferenceConfig?.default_target ?? null
      currentTask = inferenceStatus.current_task ?? null
      serverReachable = inferenceStatus.server_reachable
      inferenceLastMessage = inferenceStatus.last_message ?? null
    }

    if (inferenceConfig) {
      inferenceTargets = inferenceConfig.targets ?? []
      if (!inferenceTarget) inferenceTarget = inferenceConfig.default_target ?? null
    }
  } catch (error) {
    console.error('Inference backend unavailable', error)
  }

  try {
    const [devicesResult, systemInfoResult] = await healthRequests

    if (!devicesResult.error && devicesResult.data) {
      const shaped = shapeDevices(devicesResult.data, { excludeIds: ['vr_headset'] })
      cameras = shaped.cameras
      teleop = shaped.teleop
      robots = shaped.robots
      healthAvailable = true
    }

    if (!systemInfoResult.error && systemInfoResult.data) {
      workflowState = systemInfoResult.data.workflow_state
      controlMode = systemInfoResult.data.control_mode
    }
  } catch (error) {
    console.error('Device health unavailable', error)
  }

  return {
    inferenceActive,
    inferenceTarget,
    currentTask,
    serverReachable,
    inferenceLastMessage,
    inferenceTargets,
    healthAvailable,
    workflowState,
    controlMode,
    cameras,
    teleop,
    robots,
  }
}

export default function Inference({
  loaderData: {
    inferenceActive,
    inferenceTarget,
    currentTask,
    serverReachable,
    inferenceLastMessage,
    inferenceTargets,
    healthAvailable,
    workflowState,
    cameras,
    teleop,
    robots,
  },
}: Route.ComponentProps) {
  usePollLoader(1000)

  return (
    <main className='screen:gap-5 screen:p-5 flex h-full min-h-0 w-full flex-col gap-3 p-3'>
      <div className='grid grid-cols-6 gap-3'>
        <div className='col-span-2'>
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
        </div>
        <div className='col-span-4'>
          <SystemStatus
            teleop={teleop}
            cameras={cameras}
            robots={robots}
            sectionLabels={{ teleop: 'Control', robots: 'Feedback' }}
            workflowState={workflowState}
            healthAvailable={healthAvailable}
          />
        </div>
      </div>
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
      <Container className='shrink-0' spacing='compact' title='Controls'>
        <RobotRecovery />
      </Container>
    </main>
  )
}
