import { useCallback } from 'react'
import type { FetcherWithComponents } from 'react-router'

import { useToast } from '@/components/Toasts'
import { actionErrorMessage, type ActionResult } from '@/utils/platform'
import useOnFetcherSuccess from '@/utils/useOnFetcherSuccess'

/**
 * Toast whatever the shared TeleoperationActions fetcher came back with, if it failed.
 *
 * This used to match only `{error: <string>}`, which meant the most important failure on
 * the page — `/api/teleop` returning FastAPI's `{detail: ...}` object when get_ready
 * fails on the controller coordinator — was dropped on the floor: the backend logged and
 * returned the error, and the operator saw a button that simply did nothing.
 * `actionErrorMessage` understands every shape the routes behind this fetcher return
 * (`{error: {detail}}`, `{error: <string>}`, and a 2xx `{status: 'error', message}`).
 */
export default function useErrorFeedback(fetcher: FetcherWithComponents<unknown>) {
  const toast = useToast()
  const errorFeedback = useCallback(() => {
    if (typeof fetcher.data !== 'object' || fetcher.data === null) return
    const message = actionErrorMessage(fetcher.data as ActionResult)
    if (message === null) return
    toast.show(message)
  }, [fetcher, toast])
  useOnFetcherSuccess(fetcher, errorFeedback)
}
