import clsx from 'clsx'
import { Cpu, Server } from 'lucide-react'

import type { InferenceTarget } from '@/components/InferenceControl/types'

import parseEndpoint from './parseEndpoint'

function Field({ label, value }: { label: string; value: string }) {
  return (
    <span className='flex flex-row items-baseline gap-2'>
      <span className='action text-adriatic-300'>{label}</span>
      <span className='text font-mono'>{value}</span>
    </span>
  )
}

export default function TargetRow({ target }: { target: InferenceTarget }) {
  const parsed = parseEndpoint(target.endpoint)
  const reachable = target.reachable ?? null

  return (
    <div className='bg-pastel-grey-200 flex w-full flex-row flex-wrap items-center gap-x-6 gap-y-2 rounded-sm px-4 py-3'>
      {target.type === 'remote' ? (
        <Server className='stroke-franka-blue-600 h-5 w-5 shrink-0 fill-none' />
      ) : (
        <Cpu className='stroke-franka-blue-600 h-5 w-5 shrink-0 fill-none' />
      )}
      <span className='text w-32 shrink-0 font-bold'>{target.name}</span>
      <span className='action text-adriatic-300 w-16 shrink-0'>{target.type}</span>
      {parsed ? (
        <span className='flex flex-row flex-wrap gap-x-6 gap-y-1'>
          <Field label='Protocol' value={parsed.protocol} />
          <Field label='Host' value={parsed.host} />
          <Field label='Port' value={parsed.port} />
        </span>
      ) : (
        <span className='text text-adriatic-200'>local (no network endpoint)</span>
      )}
      <span className='ms-auto flex shrink-0 flex-row items-center gap-2'>
        <span
          className={clsx(
            'h-2.5 w-2.5 shrink-0 rounded-full',
            reachable === true && 'bg-positive',
            reachable === false && 'bg-negative',
            reachable === null && 'bg-adriatic-200',
          )}
        />
        <span className='action'>
          {reachable === true ? 'reachable' : reachable === false ? 'unreachable' : 'unknown'}
        </span>
      </span>
    </div>
  )
}
