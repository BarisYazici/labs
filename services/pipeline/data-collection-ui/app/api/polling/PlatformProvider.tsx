import { createContext, useContext } from 'react'
import { useRouteLoaderData } from 'react-router'

import { EMPTY_PLATFORM, type PlatformStatus } from '@/api/data-collection/platform'

import usePlatform from './usePlatform'

/**
 * ONE `/api/platform` poller per tab, shared by every consumer.
 *
 * `Header` (mounted on every route) and the COLLECT route's Platform panel both need
 * live platform state. Calling `usePlatform` in each of them ran two independent 2000 ms
 * pollers against the same backend — the one that is also driving the arms — for one
 * piece of state. This UI has a documented lag incident behind it, so the request rate is
 * not a free variable. The provider runs the poll once and both read the result.
 *
 * The context defaults to `EMPTY_PLATFORM` rather than throwing when a consumer renders
 * outside the provider: `Header` is mounted from `root`'s `Layout`, which also renders
 * the boot/error screens, and a header that throws would replace a useful error page with
 * a blank one.
 */
const PlatformContext = createContext<PlatformStatus>(EMPTY_PLATFORM)

export function PlatformProvider({ children }: { children: React.ReactNode }) {
  // Seeded from root's own loader fetch so the first server-rendered paint already
  // carries correct chips, instead of flashing an empty header until the first poll.
  const rootData = useRouteLoaderData<{ platform: PlatformStatus }>('root')
  const platform = usePlatform(rootData?.platform ?? EMPTY_PLATFORM)

  return <PlatformContext value={platform}>{children}</PlatformContext>
}

/** The shared platform state. */
export default function usePlatformContext(): PlatformStatus {
  return useContext(PlatformContext)
}
