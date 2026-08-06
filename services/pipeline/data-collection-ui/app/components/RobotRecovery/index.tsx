import { useFetcher } from 'react-router'

// Robot recovery / gravity-comp. Decoupled from inference: a reflex deactivates
// the hardware + drops all controllers, so the operator needs to recover and
// hand-guide the arm independently. Gravity-comp recovers first, then makes the
// arm compliant. Both are no-ops if a Desk user-stop / dropped FCI needs Desk.
export default function RobotRecovery({ arm = null }: { arm?: string | null }) {
  const fetcher = useFetcher()
  const isBusy = fetcher.state !== 'idle'

  const actionError =
    fetcher.state === 'idle'
      ? ((fetcher.data as { error?: { detail?: string } } | undefined)?.error?.detail ?? null)
      : null

  // Empty payload on a single-arm rig => byte-identical request to today's.
  const payload: Record<string, string> = arm ? { arm } : {}

  const onRecover = () => {
    if (isBusy) return
    fetcher.submit(payload, { action: '/api/robot-recover', method: 'post' })
  }

  const onGravityComp = () => {
    if (isBusy) return
    fetcher.submit(payload, { action: '/api/robot-gravity-comp', method: 'post' })
  }

  return (
    <div className='flex shrink-0 flex-row flex-wrap items-center gap-3'>
      <span className='action text-adriatic-200 shrink-0'>{arm ? `Robot ${arm}` : 'Robot'}</span>
      <button
        type='button'
        data-vr-control
        onClick={onGravityComp}
        disabled={isBusy}
        title='Recover the arm and put it in gravity-compensation (compliant / hand-guidable) mode'
        className='action keyboard-focus bg-pastel-grey-300 disabled:text-adriatic-200 h-9 shrink-0 cursor-pointer rounded-sm px-3 disabled:cursor-not-allowed'
      >
        Gravity comp
      </button>
      <button
        type='button'
        data-vr-control
        onClick={onRecover}
        disabled={isBusy}
        title='Recover the arm after a reflex (re-activate hardware + broadcasters)'
        className='action keyboard-focus bg-pastel-grey-300 disabled:text-adriatic-200 h-9 shrink-0 cursor-pointer rounded-sm px-3 disabled:cursor-not-allowed'
      >
        Recover
      </button>
      {actionError && (
        <span role='alert' className='text text-negative-600 truncate'>
          {actionError}
        </span>
      )}
    </div>
  )
}
