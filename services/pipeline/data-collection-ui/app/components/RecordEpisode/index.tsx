import Alert from '@/components/Alert'
import Container from '@/components/Container'
import Separator from '@/components/Container/Separator'

type RecordEpisodeProps = {
  workflowState: string
  recordingState: string
  duration?: string
  episodeCount?: number
}

function getLabel(state: string): string {
  return state.charAt(0).toUpperCase() + state.slice(1).toLowerCase()
}

// Teleop is the entry point recording needs, not a manually-selected control mode —
// the backend now switches into TELEOP itself when teleop starts (from IDLE or
// INFERENCE alike). workflowState === 'IDLE' means teleop hasn't been started yet.
function getAlert(workflowState: string, recordingState: string): string | null {
  if (recordingState === 'REVIEWING') return 'Recording ended. You can now save or discard the episode.'
  if (recordingState === 'RECORDING') return 'Recording in progress. You can stop recording at any time.'
  if (workflowState === 'IDLE') return 'Recording is disabled. Start teleoperation to collect data.'
  if (workflowState === 'SYNCING') return 'Engaging arm — waiting for leader targets…'
  if (workflowState === 'READY') return 'Engage the arm to start recording.'
  if (workflowState === 'FOLLOWING') return 'Ready to record.'
  return null
}

export default function RecordEpisode({
  workflowState,
  recordingState,
  duration,
  episodeCount,
}: RecordEpisodeProps) {
  const alert = getAlert(workflowState, recordingState)

  return (
    <Container spacing='compact' title='Record episode'>
      {episodeCount !== undefined && (
        <>
          <Separator />
          <div className='fullbleed padding flex flex-row justify-between'>
            <span className='text text-franka-blue-200'>Episodes</span>
            <span className='action bg-pastel-grey-300 shrink-0 rounded-sm px-2 py-0.5'>{episodeCount} episodes</span>
          </div>
        </>
      )}
      <Separator />
      <div className='fullbleed padding flex flex-row justify-between'>
        <span className='text text-franka-blue-200'>Workflow</span>
        <span className='text'>{getLabel(workflowState)}</span>
      </div>
      <Separator />
      <div className='fullbleed padding flex flex-row justify-between'>
        <span className='text text-franka-blue-200'>Recording</span>
        <span className='text'>
          {getLabel(recordingState)}
          {recordingState !== 'IDLE' && duration && ` (${duration} min)`}
        </span>
      </div>
      {alert && (
        <>
          <Separator />
          <Alert>{alert}</Alert>
        </>
      )}
    </Container>
  )
}
