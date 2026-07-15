import clsx from 'clsx'
import { useEffect, useState } from 'react'
import { useFetcher } from 'react-router'

import Button from '@/components/Button'

import type { InferenceTarget } from './types'

type InferenceControlProps = {
  inferenceActive: boolean
  inferenceTarget: string | null
  currentTask: string | null
  serverReachable: boolean
  lastMessage: string | null
  availableTargets: InferenceTarget[]
}

export default function InferenceControl({
  inferenceActive,
  inferenceTarget,
  currentTask,
  serverReachable,
  lastMessage,
  availableTargets,
}: InferenceControlProps) {
  const fetcher = useFetcher()
  const isBusy = fetcher.state !== 'idle'

  const [selectedTarget, setSelectedTarget] = useState(inferenceTarget ?? availableTargets[0]?.name ?? '')
  const [taskInput, setTaskInput] = useState(currentTask ?? '')
  const [targetDirty, setTargetDirty] = useState(false)
  const [taskDirty, setTaskDirty] = useState(false)

  // Sync from the polled loader whenever the user isn't mid-edit. Previously this
  // only happened while inferenceActive, so the select/input went stale after a
  // backend restart or an out-of-band change.
  useEffect(() => {
    if (!targetDirty && inferenceTarget) setSelectedTarget(inferenceTarget)
  }, [targetDirty, inferenceTarget])
  useEffect(() => {
    if (!taskDirty) setTaskInput(currentTask ?? '')
  }, [taskDirty, currentTask])

  // A completed action (success or failure) hands ownership back to the server.
  useEffect(() => {
    if (fetcher.state === 'idle' && fetcher.data !== undefined) {
      setTargetDirty(false)
      setTaskDirty(false)
    }
  }, [fetcher.state, fetcher.data])

  // Seed the selector once targets become available (e.g. backend was briefly unreachable).
  useEffect(() => {
    if (!selectedTarget && availableTargets.length > 0) {
      setSelectedTarget(inferenceTarget ?? availableTargets[0].name)
    }
  }, [availableTargets, inferenceTarget, selectedTarget])

  const actionError =
    fetcher.state === 'idle'
      ? ((fetcher.data as { error?: { detail?: string } } | undefined)?.error?.detail ?? null)
      : null

  const onStart = () => {
    if (inferenceActive || isBusy || !selectedTarget) return
    fetcher.submit({ target: selectedTarget, task: taskInput }, { action: '/api/inference-start', method: 'post' })
  }

  const onStop = () => {
    if (!inferenceActive || isBusy) return
    fetcher.submit({}, { action: '/api/inference-stop', method: 'post' })
  }

  const onSetTask = () => {
    if (isBusy || !taskInput) return
    fetcher.submit({ task: taskInput }, { action: '/api/inference-set-task', method: 'post' })
  }

  return (
    <div className='flex w-full shrink-0 flex-col gap-3'>
      <h3 className='header'>Inference</h3>

      <div className='flex w-full flex-row flex-wrap items-end gap-3'>
        <label className='flex shrink-0 flex-col gap-1'>
          <span className='action'>Target</span>
          <select
            value={selectedTarget}
            disabled={inferenceActive || isBusy}
            onChange={(e) => {
              setTargetDirty(true)
              setSelectedTarget(e.target.value)
            }}
            className='text keyboard-focus bg-pastel-grey-200 disabled:text-adriatic-200 h-9 w-48 cursor-pointer rounded-sm px-2 disabled:cursor-not-allowed'
          >
            {availableTargets.length === 0 && <option value=''>No targets available</option>}
            {availableTargets.map((target) => (
              <option key={target.name} value={target.name}>
                {`${target.name} (${target.type})`}
              </option>
            ))}
          </select>
        </label>

        <label className='flex min-w-64 grow flex-col gap-1'>
          <span className='action'>Task</span>
          <input
            type='text'
            value={taskInput}
            disabled={isBusy}
            placeholder='Language instruction'
            onChange={(e) => {
              setTaskDirty(true)
              setTaskInput(e.target.value)
            }}
            className='text keyboard-focus bg-pastel-grey-200 disabled:text-adriatic-200 placeholder:text-adriatic-200 h-9 w-full rounded-sm px-2 disabled:cursor-not-allowed'
          />
        </label>

        <button
          type='button'
          onClick={onSetTask}
          disabled={isBusy || !taskInput}
          className='action keyboard-focus bg-pastel-grey-300 disabled:text-adriatic-200 h-9 shrink-0 cursor-pointer rounded-sm px-3 disabled:cursor-not-allowed'
        >
          Set
        </button>

        {inferenceActive ? (
          <Button variant='negative' type='button' onClick={onStop} disabled={!inferenceActive || isBusy}>
            <span className='text'>Stop inference</span>
          </Button>
        ) : (
          <Button variant='primary' type='button' onClick={onStart} disabled={isBusy || !selectedTarget}>
            <span className='text'>Start inference</span>
          </Button>
        )}
      </div>

      <div className='flex w-full flex-row flex-wrap items-center gap-x-4 gap-y-1'>
        <span className='text shrink-0'>{inferenceActive ? 'Running' : 'Stopped'}</span>
        {inferenceTarget && <span className='action shrink-0'>{inferenceTarget}</span>}
        <span className='flex shrink-0 flex-row items-center gap-2'>
          <span
            className={clsx('h-2.5 w-2.5 shrink-0 rounded-full', serverReachable ? 'bg-positive' : 'bg-negative')}
          />
          <span className='action'>{serverReachable ? 'server reachable' : 'server unreachable'}</span>
        </span>
        {actionError && (
          <span role='alert' className='text text-negative-600 truncate'>
            {actionError}
          </span>
        )}
        {lastMessage && <span className='text text-adriatic-200 truncate'>{lastMessage}</span>}
      </div>
    </div>
  )
}
