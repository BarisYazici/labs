import { useEffect } from 'react'
import { useFetcher } from 'react-router'

import type { PlatformStatus } from '@/api/data-collection/platform'

/**
 * Poll /api/platform independently of route revalidation.
 *
 * 2000 ms, not 1000: this UI has a documented lag incident behind it, and on the
 * COLLECT route this poll runs *alongside* the existing usePollLoader(500) route
 * revalidation. Two loaders at 500 ms would double the request rate on the same
 * backend that is also driving the arms.
 */
export default function usePlatform(initial: PlatformStatus, intervalMs = 2000): PlatformStatus {
  const fetcher = useFetcher<PlatformStatus>()
  const load = fetcher.load

  useEffect(() => {
    const tick = () => {
      if (document.visibilityState === 'visible') load('/api/platform')
    }
    tick()
    const id = setInterval(tick, intervalMs)
    document.addEventListener('visibilitychange', tick)
    return () => {
      clearInterval(id)
      document.removeEventListener('visibilitychange', tick)
    }
  }, [load, intervalMs])

  return fetcher.data ?? initial
}
