import { describe, expect, it } from 'vitest'

import type { PlatformStatus } from '@/api/data-collection/platform'

import { armCardModel, baseCardModel, healthChips, showInferenceNav, showPlatformPanel, spineCardModel } from './platform'

const MOBILE: PlatformStatus = {
  arms: {
    left: { name: 'left', coordinator_state: 'FOLLOWING', mux_source: 'vr', mux_status: 'active_source=vr state=active', error: null },
    right: { name: 'right', coordinator_state: 'IDLE', mux_source: 'idle', mux_status: 'active_source=idle state=idle', error: null },
  },
  spine: { state: 'SwitchedOn', position_mm: 250, error_code: null, error_description: null, ros_reachable: true, error: null },
  base: { alive: true, last_twist_age_s: 0.05, last_odom_age_s: 0.02, error: null },
  inference_enabled: false,
}

const DROID: PlatformStatus = {
  arms: { fr3: { name: 'fr3', coordinator_state: 'FOLLOWING', mux_source: 'vr', mux_status: null, error: null } },
  spine: null,
  base: null,
  inference_enabled: true,
}

describe('healthChips', () => {
  it('emits one chip per declared unit, arms first, in registry order', () => {
    expect(healthChips(MOBILE).map((chip) => chip.id)).toEqual(['arm:left', 'arm:right', 'spine', 'base'])
  })

  it('emits exactly one chip for the single-arm fr3_droid case', () => {
    const chips = healthChips(DROID)
    expect(chips).toHaveLength(1)
    expect(chips[0].id).toBe('arm:fr3')
    expect(chips[0].label).toBe('FR3')
    expect(chips[0].value).toBe('Teleop · FOLLOWING')
    expect(chips[0].tone).toBe('positive')
  })

  it('maps the mux source to the operator-facing mode vocabulary', () => {
    expect(healthChips(MOBILE)[1].value).toBe('Idle · IDLE')
  })

  it('renders a unit error in place of the state and turns the chip negative', () => {
    const broken: PlatformStatus = {
      ...MOBILE,
      arms: { ...MOBILE.arms, right: { ...MOBILE.arms.right, error: 'controller_coordinator/state: no data (timeout)' } },
    }
    const chip = healthChips(broken)[1]
    expect(chip.tone).toBe('negative')
    expect(chip.value).toContain('no data (timeout)')
  })

  it('shows the spine ROS/REST split brain distinctly from a fault', () => {
    const split: PlatformStatus = { ...MOBILE, spine: { ...MOBILE.spine!, ros_reachable: false, state: 'UNKNOWN', error: 'ROS services unreachable (get_state: timed out)' } }
    const faulted: PlatformStatus = { ...MOBILE, spine: { ...MOBILE.spine!, state: 'Fault' } }
    expect(healthChips(split)[2].value).toBe('ROS unreachable')
    expect(healthChips(faulted)[2].value).toBe('Fault')
    expect(healthChips(faulted)[2].tone).toBe('negative')
  })

  it('returns no chips for an empty registry', () => {
    expect(healthChips({ arms: {}, spine: null, base: null, inference_enabled: true })).toEqual([])
  })
})

describe('gating', () => {
  it('hides the platform panel for a single-arm rig with no spine or base', () => {
    expect(showPlatformPanel(DROID)).toBe(false)
  })

  it('shows the platform panel for the mobile rig', () => {
    expect(showPlatformPanel(MOBILE)).toBe(true)
  })

  it('shows the panel for an arms-only multi-arm rig', () => {
    expect(showPlatformPanel({ ...MOBILE, spine: null, base: null })).toBe(true)
  })

  it('gates the INFERENCE nav on the registry', () => {
    expect(showInferenceNav(DROID)).toBe(true)
    expect(showInferenceNav(MOBILE)).toBe(false)
  })
})

describe('card models', () => {
  it('allows engaging an idle arm and stopping a following one', () => {
    expect(armCardModel(MOBILE.arms.right).canEngage).toBe(true)
    expect(armCardModel(MOBILE.arms.left).canStop).toBe(true)
  })

  it('formats the spine height in mm and never exposes a jog control', () => {
    expect(spineCardModel(MOBILE.spine!).heightMm).toBe('250.0 mm')
    expect(spineCardModel({ ...MOBILE.spine!, position_mm: null }).heightMm).toBe('—')
  })

  it('labels base freshness from the newest of the two topics', () => {
    expect(baseCardModel(MOBILE.base!).ageLabel).toBe('0.02 s')
    expect(baseCardModel({ ...MOBILE.base!, alive: false, last_twist_age_s: null, last_odom_age_s: null }).ageLabel).toBe('no data')
  })
})
