import { useState } from 'react'
import { useFetcher } from 'react-router'

import type { ArmStatus, PlatformStatus, SpineStatus } from '@/api/data-collection/platform'
import Container from '@/components/Container'
import RobotRecovery from '@/components/RobotRecovery'
import {
  type ArmAction,
  armCardModel,
  baseCardModel,
  chipClassName,
  engageAllOrder,
  robotRecoveryArm,
  showPlatformPanel,
  type SpineAction,
  spineCardModel,
} from '@/utils/platform'

type ActionResult = { status?: string; message?: string }

const BUTTON_CLASS =
  'action keyboard-focus bg-pastel-grey-300 disabled:text-adriatic-200 h-9 shrink-0 cursor-pointer rounded-sm px-3 disabled:cursor-not-allowed'

function actionErrorFrom(fetcher: ReturnType<typeof useFetcher>): string | null {
  if (fetcher.state !== 'idle') return null
  const result = fetcher.data as ActionResult | undefined
  return result?.status === 'error' ? (result.message ?? null) : null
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
        {/* Per spec §4: an armed error replaces the state badge outright rather than
            hiding behind a tooltip — this is an actionable per-arm fault, not decoration. */}
        {model.error ? (
          <span role='alert' className='text text-negative-600 truncate' title={model.error}>
            {model.error}
          </span>
        ) : (
          <span className={chipClassName(model.tone)} title={arm.mux_status ?? ''}>
            {model.state}
          </span>
        )}
      </div>
      <span className='text text-adriatic-200'>Source: {model.source}</span>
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

  return (
    <div className='bg-pastel-grey-100 flex min-w-64 shrink-0 flex-col gap-2 rounded-sm p-3'>
      <div className='flex flex-row items-center justify-between gap-2'>
        <span className='text font-bold'>SPINE</span>
        <span className={chipClassName(model.tone)} title={spine.error_description ?? ''}>
          {model.state}
        </span>
      </div>
      <span className='text text-adriatic-200'>{model.heightMm}</span>
      {!spine.ros_reachable && (
        <span role='alert' className='text text-negative-600 truncate'>
          {['ROS unreachable', spine.error].filter(Boolean).join(': ')}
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
  const [results, setResults] = useState<Record<string, ActionResult>>({})

  const onEngageAll = async () => {
    if (isRunning) return
    setIsRunning(true)
    setResults({})
    // Sequential, not Promise.all: a partial failure must stay attributable to its
    // arm, and running one at a time keeps each result keyed as it lands rather
    // than racing writes into the same state.
    for (const arm of engageAllOrder(platform)) {
      const body = new FormData()
      body.set('arm', arm)
      body.set('action', 'engage')
      const response = await fetch('/api/arm-action', { method: 'POST', body })
      const result = (await response.json()) as ActionResult
      setResults((previous) => ({ ...previous, [arm]: result }))
    }
    setIsRunning(false)
  }

  return (
    <div className='flex flex-row flex-wrap items-center gap-3'>
      <button type='button' data-vr-control onClick={onEngageAll} disabled={isRunning} className={BUTTON_CLASS}>
        Engage All
      </button>
      {Object.entries(results).map(
        ([arm, result]) =>
          result.status === 'error' && (
            <span key={arm} role='alert' className='text text-negative-600 truncate'>
              {arm}: {result.message}
            </span>
          ),
      )}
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
