import { data } from 'react-router'

import usePlatformContext from '@/api/polling/PlatformProvider'
import usePollLoader from '@/api/polling/usePollLoader'
import Container from '@/components/Container'
import PlatformPanel from '@/components/PlatformPanel'
import RecordEpisode from '@/components/RecordEpisode'
import RobotRecovery from '@/components/RobotRecovery'
import StatusNotice from '@/components/StatusNotice'
import SystemStatus from '@/components/SystemStatus'
import Task from '@/components/Task'
import TeleoperationActions from '@/components/TeleoperationActions'
import VrUiNavigation from '@/components/VrUiNavigation'
import { WebsocketCanvas } from '@/components/WebsocketCanvas/WebsocketCanvas'
import { CookieScope } from '@/sessions/CookieScope'
import { getTask, verifyTask } from '@/sessions/task'
import { showPlatformPanel, showStandaloneRobotRecovery } from '@/utils/platform'
import secondsToMMSS from '@/utils/secondsToMMSS'
import shapeDevices from '@/utils/shapeDevices'
import { controlModeNotice, workflowStopNotice } from '@/utils/statusNotices'
import unwrapOrThrow from '@/utils/unwrapOrThrow'

import type { Route } from './+types/index'

export function meta() {
  return [{ title: 'Franka Data Collection' }, { name: 'description', content: 'Record teleoperation data' }]
}

export async function loader({
  request,
  context: { DATA_COLLECTION_CLIENT: client, DATA_COLLECTION_URL: url },
}: Route.LoaderArgs) {
  const cookieScope = new CookieScope(request)
  const [systemInfo, devices, tasks] = await Promise.all([
    unwrapOrThrow(client.GET('/api/v1/system/info')),
    unwrapOrThrow(client.GET('/api/v1/devices')),
    unwrapOrThrow(client.GET('/api/v1/tasks')),
  ])

  await verifyTask(cookieScope, client, tasks)
  const activeEpisodeId = systemInfo.active_episode?.id
  const episodeCount = systemInfo.episode_count

  const task_id = await getTask(cookieScope)

  const { cameras, teleop, robots } = shapeDevices(devices, { url })

  const workflowState = systemInfo.workflow_state
  const recordingState = systemInfo.recording_state
  // Both of these drive persistent notices in the page (see StatusNotice). They come
  // from this route's own loader, not from root's: this loader revalidates every 500 ms
  // (usePollLoader below), whereas root's only runs on navigation — a sticky
  // "control unavailable" that cleared itself would be worse than not showing it.
  const controlModeAvailable = systemInfo.control_mode_available
  const controlModeMessage = systemInfo.control_mode_message ?? null
  const workflowStopReason = systemInfo.workflow_stop_reason ?? null

  let duration: string | undefined

  if (activeEpisodeId) {
    const { data: episodeData } = await client.GET('/api/v1/episodes/{episode_id}', {
      params: { path: { episode_id: activeEpisodeId } },
    })

    if (recordingState === 'RECORDING') {
      if (episodeData && typeof episodeData.created_at === 'string') {
        duration = secondsToMMSS((Date.now() - new Date(episodeData.created_at).getTime()) / 1000)
      }
    }
    if (recordingState === 'REVIEWING') {
      if (episodeData && typeof episodeData.duration_seconds === 'number') {
        duration = secondsToMMSS(episodeData.duration_seconds)
      }
    }
  }

  return data(
    {
      workflowState,
      recordingState,
      controlModeAvailable,
      controlModeMessage,
      workflowStopReason,
      duration,
      episodeCount,
      cameras,
      robots,
      teleop,
      tasks,
      activeTask: tasks.find((task) => task.task_id === task_id)!,
    },
    {
      headers: cookieScope.headers,
    },
  )
}

export default function Home({
  loaderData: {
    workflowState,
    recordingState,
    controlModeAvailable,
    controlModeMessage,
    workflowStopReason,
    duration,
    episodeCount,
    cameras,
    robots,
    teleop,
    tasks,
    activeTask,
  },
}: Route.ComponentProps) {
  usePollLoader(500)
  // Platform state is NOT part of this route's own loader: that loader revalidates
  // every 500 ms (usePollLoader above), and fetching /api/v1/platform on every one
  // of those ticks would run it 4x the intended 2000 ms cadence. Read the tab's single
  // shared poller (root's PlatformProvider, 2000 ms) instead.
  const platform = usePlatformContext()
  // A positive signal, not "panel absent": an EMPTY registry (0 arms, e.g. the
  // platform fetch failing) must not fall back to the standalone parameterless
  // button — see showStandaloneRobotRecovery.
  const standaloneRobotRecovery = showStandaloneRobotRecovery(platform)

  return (
    <main className='screen:gap-5 screen:p-5 flex h-full min-h-0 w-full flex-col gap-3 p-3'>
      <VrUiNavigation endpoint='/api/vr-ui-events' />
      {/* Persistent, not toasts: both describe a condition that is still true, so an
          operator who looks away must still be able to find out why nothing moves. */}
      <StatusNotice notice={controlModeNotice(controlModeAvailable, controlModeMessage)} />
      <PlatformPanel platform={platform} />
      <div className='grid grid-cols-6 gap-3'>
        <div className='col-span-2'>
          <RecordEpisode
            workflowState={workflowState}
            recordingState={recordingState}
            duration={duration}
            episodeCount={episodeCount}
          />
        </div>
        <div className='col-span-4'>
          <SystemStatus teleop={teleop} cameras={cameras} robots={robots} />
        </div>
      </div>
      <div className='screen:gap-6 bg-pastel-grey-100 screen:p-5 flex w-full flex-row justify-around gap-3 overflow-auto rounded-sm p-3'>
        {cameras.map(({ name, wsUrl, status }) => (
          <WebsocketCanvas key={wsUrl} status={status} name={name} url={wsUrl} />
        ))}
      </div>
      <Task tasks={tasks} activeTask={activeTask} recordingState={recordingState} />
      <Container className='shrink-0' spacing='compact' title='Controls'>
        {/* A single coordinator dropping stops the WHOLE workflow — recording included —
            and the buttons below just quietly revert to "Start teleoperation". Say why,
            right where the operator is about to press them again. */}
        <StatusNotice notice={workflowStopNotice(workflowStopReason)} />
        {/* flex-wrap: Container has overflow-hidden (see .section-container), so if the
            teleop button group + RobotRecovery don't fit on one line, RobotRecovery must
            wrap to a new row rather than get clipped/invisible past the edge. */}
        <div className='flex w-full shrink-0 flex-row flex-wrap gap-9'>
          <TeleoperationActions workflowState={workflowState} recordingState={recordingState} />
          {standaloneRobotRecovery && <RobotRecovery />}
          {/* Neither the standalone button nor the panel (PlatformPanel returns null
              for an empty registry) can render anything useful while platform state
              hasn't loaded yet or the fetch is failing — say so instead of silently
              showing nothing, which reads as "there is no robot to recover". */}
          {!standaloneRobotRecovery && !showPlatformPanel(platform) && (
            <span className='text text-adriatic-200 self-center'>Platform status unavailable</span>
          )}
        </div>
      </Container>
    </main>
  )
}
