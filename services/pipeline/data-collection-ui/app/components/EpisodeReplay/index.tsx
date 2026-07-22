import { useEffect, useState } from 'react'

import Button from '@/components/Button'

type EpisodeReplayProps = {
  episodeId: string
  port: string
}

export default function EpisodeReplay({ episodeId, port }: EpisodeReplayProps) {
  const [mounted, setMounted] = useState(false)
  const [expanded, setExpanded] = useState(false)
  const [loaded, setLoaded] = useState(false)

  // window is only available once we're running on the client; this keeps the
  // server-rendered and hydrated markup identical for the collapsed state.
  useEffect(() => {
    setMounted(true)
  }, [])

  const viewerUrl = mounted ? `http://${window.location.hostname}:${port}/viewer/${episodeId}` : undefined

  return (
    <div className='flex w-full flex-col gap-3'>
      <Button variant='outline' type='button' aria-expanded={expanded} onClick={() => {
        if (expanded) {
          setLoaded(false)
        }
        setExpanded((prev) => !prev)
      }}>
        <span className='text'>{expanded ? 'Hide replay' : 'Show replay'}</span>
      </Button>

      {expanded && viewerUrl && (
        <div data-testid='episode-replay-viewer' className='flex w-full flex-col gap-2'>
          {/* Intentionally unmounted on collapse to free the Rerun WASM viewer instance */}
          {!loaded && (
            <span className='text text-franka-blue-200'>Preparing replay — first open takes a few seconds…</span>
          )}
          <iframe
            src={viewerUrl}
            onLoad={() => setLoaded(true)}
            title={`Episode ${episodeId} replay`}
            className='h-[75vh] w-full rounded-sm border-0'
          />
          <a
            href={viewerUrl}
            target='_blank'
            rel='noreferrer'
            className='action text-franka-blue-200 hover:text-franka-blue-600 self-start'
          >
            Open in new tab ↗
          </a>
        </div>
      )}
    </div>
  )
}
