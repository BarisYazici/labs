import { useCallback } from 'react'
import type { FetcherWithComponents } from 'react-router'

import { useToast } from '@/components/Toasts'
import useOnFetcherSuccess from '@/utils/useOnFetcherSuccess'

export default function useErrorFeedback(fetcher: FetcherWithComponents<unknown>) {
  const toast = useToast()
  const errorFeedback = useCallback(() => {
    if (
      typeof fetcher.data !== 'object' ||
      fetcher.data === null ||
      !('error' in fetcher.data) ||
      typeof fetcher.data.error !== 'string'
    )
      return
    toast.show(fetcher.data.error)
  }, [fetcher, toast])
  useOnFetcherSuccess(fetcher, errorFeedback)
}
