import { TriangleAlert } from 'lucide-react'

import type { StatusNotice } from '@/utils/statusNotices'

/**
 * A persistent operator notice — deliberately not a toast.
 *
 * Renders nothing when there is nothing to say, so callers can pass a nullable model
 * straight through (`<StatusNotice notice={controlModeNotice(...)} />`) without their own
 * conditional.
 */
export default function StatusNotice({ notice }: { notice: StatusNotice | null }) {
  if (notice === null) return null

  return (
    <div
      role='status'
      className='bg-critical-lemon flex w-full shrink-0 flex-row items-start justify-start gap-2 rounded-sm px-4 py-3 text-black'
    >
      <TriangleAlert className='mt-0.5 h-5 w-5 shrink-0 stroke-black' />
      <span className='text max-w-[110ch]'>
        <span className='font-bold'>{notice.title}: </span>
        {notice.detail}
      </span>
    </div>
  )
}
