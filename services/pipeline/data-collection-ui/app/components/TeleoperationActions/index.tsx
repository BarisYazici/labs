import { CircleQuestionMark } from 'lucide-react'
import { useEffect, useRef, useState } from 'react'
import { useFetcher } from 'react-router'

import { useToast } from '@/components/Toasts'

import { getButtonActions, KEYBOARD_CONFIG } from './config'
import TeleoperationButton from './TeleoperationButton'
import type { ButtonPlacement } from './types'
import useErrorFeedback from './useErrorFeedback'
import useReviewFeedback from './useReviewFeedback'

type TeleoperationActionsProps = {
  workflowState: string
  recordingState: string
}

const buttonOrder: ButtonPlacement[] = ['left', 'middle', 'right'] as const

// getButtonActions/config.ts always defines all three placements for every
// (workflowState, recordingState) combo — enforced at compile time by
// `satisfies ButtonSet` — so this should be unreachable. Kept as a defensive
// fallback: a slot must never silently disappear from the layout, even if a
// future state is added to config.ts without updating every button set.
const PLACEHOLDER_ACTION = {
  label: 'Unavailable',
  Icon: CircleQuestionMark,
  type: 'default' as const,
  disabled: true as const,
}

export default function TeleoperationActions({ workflowState, recordingState }: TeleoperationActionsProps) {
  const fetcher = useFetcher()
  const toast = useToast()
  useReviewFeedback(fetcher)
  useErrorFeedback(fetcher)
  const isBusy = fetcher.state !== 'idle'

  const [stableWorkflow, setStableWorkflow] = useState(workflowState)
  const [stableRecording, setStableRecording] = useState(recordingState)

  const htmlButtonsRef = useRef<{
    [Key in ButtonPlacement]: HTMLButtonElement | null
  }>({
    left: null,
    middle: null,
    right: null,
  })

  useEffect(() => {
    if (!isBusy) {
      setStableWorkflow(workflowState)
      setStableRecording(recordingState)
    }
  }, [isBusy, workflowState, recordingState])

  const currentButtons = getButtonActions(stableWorkflow, stableRecording)
  // "Start teleoperation" is the entry point into TELEOP: the backend now switches
  // the mux source itself when teleop starts (from IDLE or INFERENCE alike), so the
  // button set already reflects the real gating — nothing here is blocked further by
  // control mode. The only case where teleop can't be touched is mid-recording, which
  // getButtonActions already encodes (RECORDING/REVIEWING button sets disable/hide it).
  const notYetTeleoperating =
    stableRecording !== 'RECORDING' &&
    stableRecording !== 'REVIEWING' &&
    stableWorkflow !== 'FOLLOWING' &&
    stableWorkflow !== 'SYNCING' &&
    stableWorkflow !== 'READY'
  const buttonConfigRef = useRef(currentButtons)

  useEffect(() => {
    buttonConfigRef.current = currentButtons
  }, [currentButtons])

  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      // no modifiers
      if (e.repeat || e.altKey || e.ctrlKey || e.metaKey) return
      const t = e.target as HTMLElement | null
      // no text entry
      if (t?.tagName === 'INPUT' || t?.tagName === 'TEXTAREA') return
      const ce = t?.getAttribute('contenteditable')
      if (ce !== null && ce !== undefined && ce.toLowerCase() !== 'false') return
      // do not fire if previous request isn't done
      if (fetcher.state !== 'idle') return

      const buttonPlacement = KEYBOARD_CONFIG[e.key.toLowerCase()]
      if (!buttonPlacement) return
      const action = buttonConfigRef.current[buttonPlacement]
      if (!action || action.disabled || !action.options) return
      e.preventDefault()
      toast.show(
        <div className='flex flex-col gap-1'>
          <span className='leading-none'>{action.label}</span>
          <span className='text-franka-blue-200/90 leading-none font-normal'>Pressed {buttonPlacement} foot pedal</span>
        </div>,
        { duration: 1000 },
      )
      fetcher.submit(action.payload, action.options)
    }
    window.addEventListener('keydown', onKeyDown)
    return () => window.removeEventListener('keydown', onKeyDown)
  }, [fetcher, toast])

  return (
    // The Controls Container clips overflow (see .section-container), and this used to
    // sit as flat flex siblings next to RobotRecovery with no wrapping — once the row's
    // combined content (this group + helper text + RobotRecovery) exceeded the available
    // width, trailing slots were pushed past the edge and clipped, not just squeezed.
    // The 3 slots form one growing group (the w-full buttons share its width, as they
    // shared the row before); min-w keeps them usable and forces the helper text /
    // RobotRecovery to wrap below (see data-collection/index.tsx) instead of clipping.
    <div className='flex grow flex-row flex-wrap items-start gap-9'>
      <div className='flex min-w-[28rem] grow flex-row gap-9'>
        {buttonOrder.map((place) => {
          const action = currentButtons[place] ?? PLACEHOLDER_ACTION

          return (
            <TeleoperationButton
              ref={(el) => {
                htmlButtonsRef.current[place] = el
              }}
              key={place}
              Icon={action.Icon}
              placement={place}
              type={action.type}
              disabled={action.disabled || fetcher.state !== 'idle'}
              onClick={() => {
                if (action.disabled) return
                if (fetcher.state !== 'idle') return
                fetcher.submit(action.payload, action.options)
              }}
              label={action.label}
            />
          )
        })}
      </div>
      {notYetTeleoperating && (
        <p className='text text-adriatic-200 self-center'>Start teleoperation to enable recording.</p>
      )}
    </div>
  )
}
