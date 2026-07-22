import { useCallback, useEffect, useRef } from 'react'

export type VrUiNavigationSounds = {
  playNavigate: () => void
  playActivate: () => void
}

const MASTER_GAIN = 0.45
const NAVIGATE_PEAK = 0.016
const ACTIVATE_PEAK = 0.02

type AudioContextCtor = typeof AudioContext

function getAudioContextCtor(): AudioContextCtor | null {
  if (typeof window === 'undefined') return null

  const ctor = window.AudioContext ?? (window as Window & { webkitAudioContext?: AudioContextCtor }).webkitAudioContext

  return ctor ?? null
}

function isUsableContext(ctx: AudioContext | null | undefined): ctx is AudioContext {
  return ctx != null && ctx.state !== 'closed'
}

async function ensureRunningContext(ctx: AudioContext): Promise<AudioContext | null> {
  if (ctx.state === 'closed') return null
  if (ctx.state === 'running') return ctx

  try {
    await ctx.resume()
  } catch {
    return null
  }

  return ctx
}

function synthesizeNavigateTick(ctx: AudioContext, output: AudioNode, when: number): void {
  const oscillator = ctx.createOscillator()
  const envelope = ctx.createGain()

  oscillator.type = 'triangle'
  oscillator.frequency.setValueAtTime(1760, when)

  envelope.gain.setValueAtTime(0, when)
  envelope.gain.linearRampToValueAtTime(NAVIGATE_PEAK, when + 0.001)
  envelope.gain.exponentialRampToValueAtTime(0.0001, when + 0.028)

  oscillator.connect(envelope)
  envelope.connect(output)

  oscillator.start(when)
  oscillator.stop(when + 0.032)
}

function synthesizeActivateClick(ctx: AudioContext, output: AudioNode, when: number): void {
  const tone = ctx.createOscillator()
  const toneEnvelope = ctx.createGain()

  tone.type = 'sine'
  tone.frequency.setValueAtTime(640, when)
  tone.frequency.exponentialRampToValueAtTime(280, when + 0.05)

  toneEnvelope.gain.setValueAtTime(0, when)
  toneEnvelope.gain.linearRampToValueAtTime(ACTIVATE_PEAK * 0.85, when + 0.002)
  toneEnvelope.gain.exponentialRampToValueAtTime(0.0001, when + 0.055)

  tone.connect(toneEnvelope)
  toneEnvelope.connect(output)

  tone.start(when)
  tone.stop(when + 0.06)

  const frameCount = Math.max(1, Math.floor(ctx.sampleRate * 0.018))
  const noiseBuffer = ctx.createBuffer(1, frameCount, ctx.sampleRate)
  const samples = noiseBuffer.getChannelData(0)

  for (let index = 0; index < frameCount; index += 1) {
    samples[index] = (Math.random() * 2 - 1) * Math.exp(-index / (frameCount * 0.2))
  }

  const noise = ctx.createBufferSource()
  noise.buffer = noiseBuffer

  const filter = ctx.createBiquadFilter()
  filter.type = 'bandpass'
  filter.frequency.setValueAtTime(1100, when)
  filter.Q.setValueAtTime(1.4, when)

  const noiseEnvelope = ctx.createGain()
  noiseEnvelope.gain.setValueAtTime(ACTIVATE_PEAK * 0.35, when)
  noiseEnvelope.gain.exponentialRampToValueAtTime(0.0001, when + 0.022)

  noise.connect(filter)
  filter.connect(noiseEnvelope)
  noiseEnvelope.connect(output)

  noise.start(when)
  noise.stop(when + 0.025)
}

type SoundKind = 'navigate' | 'activate'

async function playSound(getContext: () => Promise<AudioContext | null>, kind: SoundKind): Promise<void> {
  const ctx = await getContext()
  if (!isUsableContext(ctx)) return

  try {
    const when = ctx.currentTime
    const output = ctx.createGain()
    output.gain.setValueAtTime(MASTER_GAIN, when)
    output.connect(ctx.destination)

    if (kind === 'navigate') {
      synthesizeNavigateTick(ctx, output, when)
    } else {
      synthesizeActivateClick(ctx, output, when)
    }
  } catch {
    // Unsupported, blocked, or torn-down context — fail silently.
  }
}

export function useVrUiNavigationSounds(): VrUiNavigationSounds {
  const contextRef = useRef<AudioContext | null>(null)

  const getContext = useCallback(async (): Promise<AudioContext | null> => {
    const AudioContextClass = getAudioContextCtor()
    if (!AudioContextClass) return null

    if (!isUsableContext(contextRef.current)) {
      try {
        contextRef.current = new AudioContextClass()
      } catch {
        return null
      }
    }

    return ensureRunningContext(contextRef.current)
  }, [])

  const playNavigate = useCallback(() => {
    void playSound(getContext, 'navigate')
  }, [getContext])

  const playActivate = useCallback(() => {
    void playSound(getContext, 'activate')
  }, [getContext])

  useEffect(() => {
    const unlock = () => {
      void getContext()
    }
    window.addEventListener('pointerdown', unlock, { once: true })
    window.addEventListener('keydown', unlock, { once: true })
    return () => {
      window.removeEventListener('pointerdown', unlock)
      window.removeEventListener('keydown', unlock)
    }
  }, [getContext])

  useEffect(() => {
    return () => {
      const ctx = contextRef.current
      contextRef.current = null

      if (isUsableContext(ctx)) {
        void ctx.close().catch(() => {
          // Context may already be closing.
        })
      }
    }
  }, [])

  return { playNavigate, playActivate }
}
