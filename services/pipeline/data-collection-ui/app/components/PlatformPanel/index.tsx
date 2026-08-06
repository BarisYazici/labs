import { useState } from 'react'
import { useFetcher } from 'react-router'

import type { ArmStatus, PlatformStatus, SpineStatus } from '@/api/data-collection/platform'
import Container from '@/components/Container'
import RobotRecovery from '@/components/RobotRecovery'
import {
  actionErrorMessage,
  type ActionResult,
  type ArmAction,
  armCardModel,
  baseCardModel,
  chipClassName,
  engageAllOrder,
  modeLabel,
  robotRecoveryArm,
  showPlatformPanel,
  type SpineAction,
  spineCardModel,
} from '@/utils/platform'

const BUTTON_CLASS =
  'action keyboard-focus bg-pastel-grey-300 disabled:text-adriatic-200 h-9 shrink-0 cursor-pointer rounded-sm px-3 disabled:cursor-not-allowed'

function actionErrorFrom(fetcher: ReturnType<typeof useFetcher>): string | null {
  if (fetcher.state !== 'idle') return null
  return actionErrorMessage(fetcher.data as ActionResult | undefined)
}

function ArmCard({ arm, platform }: { arm: ArmStatus; platform: PlatformStatus }) {
  const fetcher = useFetcher()
  const isBusy = fetcher.state !== 'idle'
  const model = armCardModel(arm)
  const actionError = actionErrorFrom(fetcher)

  const submit = (action: ArmAction) => {
    if (isBusy) return
    fetcher.submit({ arm: arm.name, action }, { action: '/api/arm-action', method: 'post' })
  }

  return (
    <div className='bg-pastel-grey-100 flex min-w-64 shrink-0 flex-col gap-2 rounded-sm p-3'>
      <div className='flex flex-row items-center justify-between gap-2'>
        <span className='text font-bold'>{arm.name.toUpperCase()}</span>
        {/* Task 12 convention: the state word stays visible always — error text is a
            secondary line below, never a replacement for the badge. */}
        <span className={chipClassName(model.tone)} title={model.error ?? arm.mux_status ?? ''}>
          {model.state}
        </span>
      </div>
      <span className='text text-adriatic-200'>Source: {modeLabel(arm.mux_source)}</span>
      <div className='flex flex-row flex-wrap items-center gap-2'>
        <button
          type='button'
          data-vr-control
          onClick={() => submit('engage')}
          disabled={!model.canEngage || isBusy}
          className={BUTTON_CLASS}
        >
          Engage
        </button>
        <button
          type='button'
          data-vr-control
          onClick={() => submit('stop')}
          disabled={!model.canStop || isBusy}
          className={BUTTON_CLASS}
        >
          Stop
        </button>
        <button
          type='button'
          data-vr-control
          onClick={() => submit('fault-reset')}
          disabled={isBusy}
          className={BUTTON_CLASS}
        >
          Fault-Reset
        </button>
      </div>
      <RobotRecovery arm={robotRecoveryArm(platform, arm.name)} />
      {model.error && (
        <span role='alert' className='text text-negative-600 truncate'>
          {model.error}
        </span>
      )}
      {actionError && (
        <span role='alert' className='text text-negative-600 truncate'>
          {actionError}
        </span>
      )}
    </div>
  )
}

function SpineCard({ spine }: { spine: SpineStatus }) {
  const fetcher = useFetcher()
  const isBusy = fetcher.state !== 'idle'
  const model = spineCardModel(spine)
  const actionError = actionErrorFrom(fetcher)

  const submit = (action: SpineAction) => {
    if (isBusy) return
    fetcher.submit({ action }, { action: '/api/spine-action', method: 'post' })
  }

  // model.error already folds in error ?? error_description (see spineCardModel);
  // ros_reachable === false is a distinct split-brain case, prefixed on top of it.
  const spineErrorText = spine.ros_reachable ? model.error : ['ROS unreachable', model.error].filter(Boolean).join(': ')

  return (
    <div className='bg-pastel-grey-100 flex min-w-64 shrink-0 flex-col gap-2 rounded-sm p-3'>
      <div className='flex flex-row items-center justify-between gap-2'>
        <span className='text font-bold'>SPINE</span>
        <span className={chipClassName(model.tone)} title={model.error ?? ''}>
          {model.state}
        </span>
      </div>
      <span className='text text-adriatic-200'>{model.heightMm}</span>
      {spineErrorText && (
        <span role='alert' className='text text-negative-600 truncate'>
          {spineErrorText}
        </span>
      )}
      <div className='flex flex-row flex-wrap items-center gap-2'>
        <button
          type='button'
          data-vr-control
          onClick={() => submit('switch-on')}
          disabled={isBusy}
          className={BUTTON_CLASS}
        >
          Switch-On
        </button>
        <button
          type='button'
          data-vr-control
          onClick={() => submit('fault-reset')}
          disabled={isBusy}
          className={BUTTON_CLASS}
        >
          Fault-Reset
        </button>
      </div>
      {actionError && (
        <span role='alert' className='text text-negative-600 truncate'>
          {actionError}
        </span>
      )}
    </div>
  )
}

function BaseCard({ alive, ageLabel, tone, error }: ReturnType<typeof baseCardModel>) {
  return (
    <div className='bg-pastel-grey-100 flex min-w-64 shrink-0 flex-col gap-2 rounded-sm p-3'>
      <div className='flex flex-row items-center justify-between gap-2'>
        <span className='text font-bold'>BASE</span>
        <span className={chipClassName(tone)}>{alive ? 'Alive' : 'Stale'}</span>
      </div>
      <span className='text text-adriatic-200'>{ageLabel}</span>
      {error && (
        <span role='alert' className='text text-negative-600 truncate'>
          {error}
        </span>
      )}
    </div>
  )
}

function EngageAll({ platform }: { platform: PlatformStatus }) {
  const [isRunning, setIsRunning] = useState(false)
  const [inFlightArm, setInFlightArm] = useState<string | null>(null)
  const [errors, setErrors] = useState<Record<string, string>>({})

  const onEngageAll = async () => {
    if (isRunning) return
    setIsRunning(true)
    setErrors({})
    try {
      // Sequential, not Promise.all: a partial failure must stay attributable to
      // its arm. Each arm gets its own try/catch so a network failure (rejected
      // fetch, not just a non-2xx response — see relayJsonAction, which always
      // resolves an RR resource route's fetch to HTTP 200) on one arm doesn't
      // abort the remaining arms in the sequence.
      for (const arm of engageAllOrder(platform)) {
        setInFlightArm(arm)
        try {
          const body = new FormData()
          body.set('arm', arm)
          body.set('action', 'engage')
          const response = await fetch('/api/arm-action', { method: 'POST', body })
          // Error detection reads the BODY, not response.ok/status: a plain fetch to
          // an RR resource route resolves data(payload, {status}) as HTTP 200
          // regardless of the status react-router was asked for.
          const result = (await response.json().catch(() => null)) as ActionResult | null
          const message = actionErrorMessage(result)
          if (message) setErrors((previous) => ({ ...previous, [arm]: message }))
        } catch (err) {
          setErrors((previous) => ({
            ...previous,
            [arm]: err instanceof Error ? err.message : 'Request failed',
          }))
        }
      }
    } finally {
      setInFlightArm(null)
      setIsRunning(false)
    }
  }

  const dismiss = (arm: string) => {
    setErrors((previous) => {
      const next = { ...previous }
      delete next[arm]
      return next
    })
  }

  return (
    <div className='flex flex-row flex-wrap items-center gap-3'>
      <button type='button' data-vr-control onClick={onEngageAll} disabled={isRunning} className={BUTTON_CLASS}>
        Engage All
      </button>
      {inFlightArm && <span className='text text-adriatic-200'>Engaging {inFlightArm}…</span>}
      {Object.entries(errors).map(([arm, message]) => (
        <span key={arm} role='alert' className='text text-negative-600 flex items-center gap-1 truncate'>
          {arm}: {message}
          <button
            type='button'
            onClick={() => dismiss(arm)}
            aria-label={`Dismiss ${arm} error`}
            className='text-adriatic-200 keyboard-focus cursor-pointer px-1 hover:text-white'
          >
            ×
          </button>
        </span>
      ))}
    </div>
  )
}

export default function PlatformPanel({ platform }: { platform: PlatformStatus }) {
  if (!showPlatformPanel(platform)) return null

  const arms = Object.entries(platform.arms)

  return (
    <Container spacing='compact' title='Platform'>
      <div className='flex w-full flex-col gap-3'>
        {arms.length > 1 && <EngageAll platform={platform} />}
        <div className='flex w-full flex-row flex-wrap gap-3'>
          {arms.map(([name, arm]) => (
            <ArmCard key={name} arm={arm} platform={platform} />
          ))}
          {platform.spine !== null && <SpineCard spine={platform.spine} />}
          {platform.base !== null && <BaseCard {...baseCardModel(platform.base)} />}
        </div>
      </div>
    </Container>
  )
}
