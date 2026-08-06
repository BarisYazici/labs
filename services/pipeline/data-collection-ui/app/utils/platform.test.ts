import { describe, expect, it } from 'vitest'

import { EMPTY_PLATFORM, type PlatformStatus } from '@/api/data-collection/platform'

import {
  actionErrorMessage,
  type ActionResult,
  armCardModel,
  baseCardModel,
  chipClassName,
  engageAllOrder,
  healthChips,
  robotRecoveryArm,
  showInferenceNav,
  showPlatformPanel,
  showStandaloneRobotRecovery,
  spineCardModel,
} from './platform'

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

  it('maps every known mux source to its operator label, and falls back to Unknown for anything else', () => {
    const withSource = (mux_source: string): PlatformStatus => ({
      ...DROID,
      arms: { fr3: { ...DROID.arms.fr3, mux_source, coordinator_state: 'IDLE' } },
    })
    expect(healthChips(withSource('policy'))[0].value).toBe('Inference · IDLE')
    expect(healthChips(withSource('mixed'))[0].value).toBe('Mixed · IDLE')
    expect(healthChips(withSource('bogus'))[0].value).toBe('Unknown · IDLE')
  })

  it('marks READY and SYNCING arms with a warning tone', () => {
    const ready: PlatformStatus = { ...DROID, arms: { fr3: { ...DROID.arms.fr3, coordinator_state: 'READY' } } }
    const syncing: PlatformStatus = { ...DROID, arms: { fr3: { ...DROID.arms.fr3, coordinator_state: 'SYNCING' } } }
    expect(healthChips(ready)[0].tone).toBe('warning')
    expect(healthChips(syncing)[0].tone).toBe('warning')
  })

  it('keeps the mode word visible and moves the error into the title, turning the chip negative', () => {
    const broken: PlatformStatus = {
      ...MOBILE,
      arms: { ...MOBILE.arms, right: { ...MOBILE.arms.right, error: 'controller_coordinator/state: no data (timeout)' } },
    }
    const chip = healthChips(broken)[1]
    expect(chip.tone).toBe('negative')
    expect(chip.value).toBe('Idle · IDLE')
    expect(chip.title).toBe('controller_coordinator/state: no data (timeout)')
  })

  it('shows the spine ROS/REST split brain distinctly from a fault', () => {
    const split: PlatformStatus = { ...MOBILE, spine: { ...MOBILE.spine!, ros_reachable: false, state: 'UNKNOWN', error: 'ROS services unreachable (get_state: timed out)' } }
    const faulted: PlatformStatus = { ...MOBILE, spine: { ...MOBILE.spine!, state: 'Fault' } }
    expect(healthChips(split)[2].value).toBe('ROS unreachable')
    expect(healthChips(faulted)[2].value).toBe('Fault')
    expect(healthChips(faulted)[2].tone).toBe('negative')
  })

  it('marks a SwitchedOn spine positive and any other reachable state warning', () => {
    expect(healthChips(MOBILE)[2].tone).toBe('positive')
    const switchingOn: PlatformStatus = { ...MOBILE, spine: { ...MOBILE.spine!, state: 'SwitchingOn' } }
    expect(healthChips(switchingOn)[2].tone).toBe('warning')
  })

  it('mirrors base aliveness in the chip tone', () => {
    expect(healthChips(MOBILE)[3].tone).toBe('positive')
    const stale: PlatformStatus = { ...MOBILE, base: { ...MOBILE.base!, alive: false } }
    expect(healthChips(stale)[3].tone).toBe('negative')
  })

  it('carries ok independently of tone, and surfaces per-unit diagnostic detail in title', () => {
    const chips = healthChips(MOBILE)
    // right is IDLE with no error: ok is true even though tone is neutral (not positive).
    expect(chips[1].ok).toBe(true)
    expect(chips[1].tone).toBe('neutral')
    expect(chips[1].title).toBe('active_source=idle state=idle')

    const erroredArm: PlatformStatus = {
      ...MOBILE,
      arms: { ...MOBILE.arms, right: { ...MOBILE.arms.right, error: 'boom' } },
    }
    expect(healthChips(erroredArm)[1].ok).toBe(false)

    // spine reachable and Fault: ok is still true (error field unset) even though tone is negative.
    const faulted: PlatformStatus = { ...MOBILE, spine: { ...MOBILE.spine!, state: 'Fault' } }
    const faultedChip = healthChips(faulted)[2]
    expect(faultedChip.ok).toBe(true)
    expect(faultedChip.tone).toBe('negative')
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

describe('showStandaloneRobotRecovery', () => {
  it('shows for a genuine single-arm rig', () => {
    expect(showStandaloneRobotRecovery(DROID)).toBe(true)
  })

  it('hides for a multi-arm rig, where the panel owns per-arm recovery', () => {
    expect(showStandaloneRobotRecovery(MOBILE)).toBe(false)
  })

  it('fails closed on an empty registry (e.g. a failed platform fetch), not open', () => {
    expect(showStandaloneRobotRecovery({ arms: {}, spine: null, base: null, inference_enabled: true })).toBe(false)
  })
})

describe('actionErrorMessage', () => {
  it('is null for a successful UnitActionResponse', () => {
    expect(actionErrorMessage({ status: 'success', message: 'ok' })).toBeNull()
  })

  it('reads message off a failed UnitActionResponse, which names the failing step', () => {
    expect(actionErrorMessage({ status: 'error', message: 'engage step failed' })).toBe('engage step failed')
  })

  it('falls back to a generic message if a failed UnitActionResponse has none', () => {
    expect(actionErrorMessage({ status: 'error' })).toBe('Request failed')
  })

  it('reads detail off a normalized non-2xx HTTP error, which carries no status field of its own', () => {
    const httpError: ActionResult = { error: { detail: 'Unknown arm left2' } }
    expect(actionErrorMessage(httpError)).toBe('Unknown arm left2')
  })

  it('reads a bare string error, the hand-rolled form /api/follower-reset still returns', () => {
    // Both shapes reach the same shared TeleoperationActions fetcher (useErrorFeedback),
    // so understanding only one of them means silently swallowing the other.
    expect(actionErrorMessage({ error: 'Engaging the arm timed out, teleoperation restarted' })).toBe(
      'Engaging the arm timed out, teleoperation restarted',
    )
    expect(actionErrorMessage({ error: '' })).toBeNull()
  })

  it('reads the detail /api/teleop now relays instead of dropping FastAPI 500s on the floor', () => {
    expect(actionErrorMessage({ error: { detail: 'Failed to start teleoperation: get_ready failed' } })).toBe(
      'Failed to start teleoperation: get_ready failed',
    )
  })

  it('is null while the request is still in flight (fetcher.data undefined) or absent', () => {
    expect(actionErrorMessage(undefined)).toBeNull()
    expect(actionErrorMessage(null)).toBeNull()
  })
})

describe('card models', () => {
  it('allows engaging an idle arm and stopping a following one', () => {
    expect(armCardModel(MOBILE.arms.right).canEngage).toBe(true)
    expect(armCardModel(MOBILE.arms.left).canStop).toBe(true)
  })

  it('gates engage on the full (coordinator_state, mux_source) truth table', () => {
    // MOBILE.arms.right has mux_source 'idle'.
    const withState = (coordinator_state: string) => armCardModel({ ...MOBILE.arms.right, coordinator_state })
    expect(withState('IDLE').canEngage).toBe(true)
    expect(withState('READY').canEngage).toBe(true)
    expect(withState('SYNCING').canEngage).toBe(true)
    // UNKNOWN is refused by the backend (it will not run the sequence blind).
    expect(withState('UNKNOWN').canEngage).toBe(false)
  })

  it('re-enables engage for a FOLLOWING arm whose mux is idle — the post-backend-restart state', () => {
    // The startup reset forces every arm's mux to idle while the coordinators keep
    // following, so after a backend restart both arms sit FOLLOWING+idle: still holding
    // the hardware, but taking no VR target. Engage is exactly the recovery, and the
    // backend handles it by appending only the select_vr step (services/platform.py's
    // engage_arm). Disabling the button here stranded the operator.
    const followingIdle = { ...MOBILE.arms.left, coordinator_state: 'FOLLOWING', mux_source: 'idle' }
    expect(armCardModel(followingIdle).canEngage).toBe(true)
  })

  it('keeps engage disabled only for the one genuine no-op: FOLLOWING with the VR source already selected', () => {
    const followingVr = { ...MOBILE.arms.left, coordinator_state: 'FOLLOWING', mux_source: 'vr' }
    expect(armCardModel(followingVr).canEngage).toBe(false)
    // A FOLLOWING arm on the policy source is not that no-op — engaging switches it to VR.
    expect(armCardModel({ ...followingVr, mux_source: 'policy' }).canEngage).toBe(true)
  })

  it('keeps stop available in every coordinator_state, including UNKNOWN, since stop_arm has no state precondition', () => {
    const withState = (coordinator_state: string) => armCardModel({ ...MOBILE.arms.right, coordinator_state })
    expect(withState('IDLE').canStop).toBe(true)
    expect(withState('READY').canStop).toBe(true)
    expect(withState('SYNCING').canStop).toBe(true)
    expect(withState('FOLLOWING').canStop).toBe(true)
    expect(withState('UNKNOWN').canStop).toBe(true)
  })

  it('formats the spine height in mm and never exposes a jog control', () => {
    expect(spineCardModel(MOBILE.spine!).heightMm).toBe('250.0 mm')
    expect(spineCardModel({ ...MOBILE.spine!, position_mm: null }).heightMm).toBe('—')
  })

  it('surfaces the spine error even when ROS is reachable, falling back to error_description', () => {
    expect(spineCardModel({ ...MOBILE.spine!, error: 'boom' }).error).toBe('boom')
    expect(spineCardModel({ ...MOBILE.spine!, error: null, error_description: 'stalled mid-sequence' }).error).toBe(
      'stalled mid-sequence',
    )
    expect(spineCardModel({ ...MOBILE.spine!, error: null, error_description: null }).error).toBeNull()
  })

  it('labels base freshness from the newest of the two topics', () => {
    expect(baseCardModel(MOBILE.base!).ageLabel).toBe('0.02 s')
    expect(baseCardModel({ ...MOBILE.base!, alive: false, last_twist_age_s: null, last_odom_age_s: null }).ageLabel).toBe('no data')
  })

  it('mirrors base aliveness in the card tone', () => {
    expect(baseCardModel(MOBILE.base!).tone).toBe('positive')
    expect(baseCardModel({ ...MOBILE.base!, alive: false }).tone).toBe('negative')
  })
})

describe('chip styling', () => {
  it('maps every tone to a distinct class set', () => {
    const tones = ['positive', 'warning', 'negative', 'neutral'] as const
    const classes = tones.map(chipClassName)
    expect(new Set(classes).size).toBe(tones.length)
    expect(chipClassName('negative')).toContain('bg-negative')
    expect(chipClassName('positive')).toContain('bg-positive')
    expect(chipClassName('warning')).toContain('bg-critical-lemon')
  })
})

describe('availability dot', () => {
  it('is driven by the unit error, not by the tone', () => {
    // An IDLE arm is reachable (dot green) even though its chip tone is neutral.
    const idle = healthChips(MOBILE)[1]
    expect(idle.tone).toBe('neutral')
    expect(idle.ok).toBe(true)

    // A Fault spine is reachable too — the fault is the value, not an outage.
    expect(healthChips({ ...MOBILE, spine: { ...MOBILE.spine!, state: 'Fault' } })[2].ok).toBe(true)
  })

  it('goes false as soon as the unit reports an error', () => {
    const broken: PlatformStatus = {
      ...MOBILE,
      arms: { ...MOBILE.arms, right: { ...MOBILE.arms.right, error: 'controller_coordinator/state: no data (timeout)' } },
    }
    expect(healthChips(broken)[1].ok).toBe(false)
  })

  it('folds base aliveness into the base dot, since a silent base reports no error', () => {
    // The base has no service to fail, so `error` stays null even when the drive
    // controller has gone quiet — a green dot over a "Stale" chip would read as
    // "the base is fine", which is the opposite of what a stale base means.
    const baseChipOf = (platform: PlatformStatus) => healthChips(platform).find((chip) => chip.id === 'base')!
    expect(baseChipOf(MOBILE).ok).toBe(true)
    expect(baseChipOf({ ...MOBILE, base: { ...MOBILE.base!, alive: false } }).ok).toBe(false)
    // An explicit error still wins, alive or not.
    expect(baseChipOf({ ...MOBILE, base: { ...MOBILE.base!, error: 'odom subscription failed' } }).ok).toBe(false)
  })
})

describe('EMPTY_PLATFORM', () => {
  it('fails closed on inference so a transient platform failure cannot show the INFERENCE nav', () => {
    // fr3_mobile_duo does not mount /api/v1/inference/* at all, so a nav item flickering
    // in while the platform fetch is failing leads straight to a dead page.
    expect(EMPTY_PLATFORM.inference_enabled).toBe(false)
    expect(showInferenceNav(EMPTY_PLATFORM)).toBe(false)
  })
})

describe('engageAllOrder', () => {
  it('returns arm names in registry order so a partial failure is attributable', () => {
    expect(engageAllOrder(MOBILE)).toEqual(['left', 'right'])
  })

  it('is empty for an empty registry', () => {
    expect(engageAllOrder({ arms: {}, spine: null, base: null, inference_enabled: true })).toEqual([])
  })
})

describe('robotRecoveryArm', () => {
  it('omits the arm on a single-arm rig so fr3_droid keeps its parameterless payload', () => {
    // The backend's resolve_arm_namespace() resolves the only declared arm when ?arm=
    // is absent, so the posted body must stay empty for fr3_droid — byte-identical
    // to today's request.
    expect(robotRecoveryArm(DROID, 'fr3')).toBeNull()
  })

  it('names the arm on a multi-arm rig, where the backend makes ?arm= mandatory', () => {
    expect(robotRecoveryArm(MOBILE, 'left')).toBe('left')
    expect(robotRecoveryArm(MOBILE, 'right')).toBe('right')
  })
})
