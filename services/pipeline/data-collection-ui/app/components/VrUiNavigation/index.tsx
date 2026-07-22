import { useEffect } from 'react'

import { useVrUiNavigationSounds } from './useVrUiNavigationSounds'

type VrUiEvent = 'left' | 'right' | 'up' | 'down' | 'activate'
type VrUiFeedback = 'navigate' | 'activate'

type VrUiEventResponse = {
  events?: Array<{
    sequence?: number
    event?: string
  }>
}

const ERROR_RETRY_MS = 500
const EVENT_TYPES = new Set<VrUiEvent>(['left', 'right', 'up', 'down', 'activate'])

function isEligibleControl(element: Element): element is HTMLElement {
  if (!(element instanceof HTMLElement) || !element.matches('[data-vr-control]')) return false
  if (element.matches(':disabled') || element.getAttribute('aria-disabled') === 'true') return false

  const style = window.getComputedStyle(element)
  const rect = element.getBoundingClientRect()

  return style.display !== 'none' && style.visibility !== 'hidden' && rect.width > 0 && rect.height > 0
}

function getEligibleControls() {
  return [...document.querySelectorAll('[data-vr-control]')].filter(isEligibleControl)
}

function nearestControl(current: HTMLElement, direction: Exclude<VrUiEvent, 'activate'>, controls: HTMLElement[]) {
  const currentRect = current.getBoundingClientRect()
  const currentX = currentRect.left + currentRect.width / 2
  const currentY = currentRect.top + currentRect.height / 2

  return controls
    .filter((control) => {
      if (control === current) return false

      const rect = control.getBoundingClientRect()
      const x = rect.left + rect.width / 2
      const y = rect.top + rect.height / 2

      return (
        (direction === 'left' && x < currentX) ||
        (direction === 'right' && x > currentX) ||
        (direction === 'up' && y < currentY) ||
        (direction === 'down' && y > currentY)
      )
    })
    .map((control) => {
      const rect = control.getBoundingClientRect()
      const x = rect.left + rect.width / 2
      const y = rect.top + rect.height / 2
      const dx = x - currentX
      const dy = y - currentY

      return { control, distance: dx * dx + dy * dy }
    })
    .sort((a, b) => a.distance - b.distance)[0]?.control
}

function handleEvent(event: VrUiEvent): VrUiFeedback | null {
  const controls = getEligibleControls()
  if (controls.length === 0) return null

  const activeElement = document.activeElement
  const current = activeElement instanceof HTMLElement && isEligibleControl(activeElement) ? activeElement : undefined

  if (!current) {
    controls[0].focus()
    if (event === 'activate') {
      controls[0].click()
      return 'activate'
    }
    return 'navigate'
  }

  if (event === 'activate') {
    current.click()
    return 'activate'
  }

  const next = nearestControl(current, event, controls)
  if (!next) return null
  next.focus()
  return 'navigate'
}

export default function VrUiNavigation({ endpoint }: { endpoint: string }) {
  const { playNavigate, playActivate } = useVrUiNavigationSounds()

  useEffect(() => {
    let after = 0
    let initialized = false
    let timeoutId: ReturnType<typeof setTimeout> | undefined
    let controller: AbortController | undefined
    let unmounted = false

    const poll = async () => {
      controller = new AbortController()
      let retryDelay = 0

      try {
        const url = new URL(endpoint, window.location.origin)
        url.searchParams.set('after', String(after))
        const response = await fetch(url, { signal: controller.signal })

        if (!response.ok) {
          retryDelay = ERROR_RETRY_MS
          return
        }

        const body = (await response.json()) as VrUiEventResponse

        for (const { sequence, event } of body.events ?? []) {
          if (typeof sequence !== 'number' || sequence <= after) continue

          after = sequence
          if (initialized && typeof event === 'string' && EVENT_TYPES.has(event as VrUiEvent)) {
            const feedback = handleEvent(event as VrUiEvent)
            if (feedback === 'navigate') playNavigate()
            if (feedback === 'activate') playActivate()
          }
        }
        initialized = true
      } catch (error) {
        if (!(error instanceof DOMException && error.name === 'AbortError')) {
          console.warn('Unable to poll VR UI events', error)
          retryDelay = ERROR_RETRY_MS
        }
      } finally {
        if (!unmounted) timeoutId = setTimeout(poll, retryDelay)
      }
    }

    void poll()

    return () => {
      unmounted = true
      if (timeoutId) clearTimeout(timeoutId)
      controller?.abort()
    }
  }, [endpoint, playActivate, playNavigate])

  return null
}
