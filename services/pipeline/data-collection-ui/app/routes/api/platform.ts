import { data } from 'react-router'

import { EMPTY_PLATFORM, fetchPlatform } from '@/api/data-collection/platform'

import type { Route } from './+types/platform'

export async function loader({ context: { DATA_COLLECTION_URL } }: Route.LoaderArgs) {
  try {
    return data(await fetchPlatform(DATA_COLLECTION_URL))
  } catch {
    // A backend that is still booting must not take the header down with it.
    return data(EMPTY_PLATFORM)
  }
}
