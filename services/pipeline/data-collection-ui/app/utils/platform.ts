import clsx from 'clsx'

import type { ArmStatus, BaseStatus, PlatformStatus, SpineStatus } from '@/api/data-collection/platform'

export type ChipTone = 'positive' | 'warning' | 'negative' | 'neutral'

export type ArmAction = 'engage' | 'stop' | 'fault-reset'
export type SpineAction = 'switch-on' | 'fault-reset'

export type HealthChip = {
  id: string
  label: string
  value: string
  tone: ChipTone
  title: string
  ok: boolean
}

const MODE_LABEL: Record<string, string> = {
  idle: 'Idle',
  vr: 'Teleop',
  policy: 'Inference',
  mixed: 'Mixed',
}

export function modeLabel(source: string): string {
  return MODE_LABEL[source] ?? 'Unknown'
}

function armTone(arm: ArmStatus): ChipTone {
  if (arm.error !== null) return 'negative'
  if (arm.coordinator_state === 'FOLLOWING') return 'positive'
  if (arm.coordinator_state === 'SYNCING' || arm.coordinator_state === 'READY') return 'warning'
  return 'neutral'
}

function armChip(arm: ArmStatus): HealthChip {
  return {
    id: `arm:${arm.name}`,
    label: arm.name.toUpperCase(),
    value: `${modeLabel(arm.mux_source)} · ${arm.coordinator_state}`,
    tone: armTone(arm),
    title: arm.error ?? arm.mux_status ?? '',
    ok: arm.error === null,
  }
}

function spineTone(spine: SpineStatus): ChipTone {
  if (!spine.ros_reachable || spine.state === 'Fault' || spine.state === 'FaultReactionActive') return 'negative'
  if (spine.state === 'SwitchedOn') return 'positive'
  return 'warning'
}

function spineChip(spine: SpineStatus): HealthChip {
  return {
    id: 'spine',
    label: 'SPINE',
    value: !spine.ros_reachable ? 'ROS unreachable' : spine.state,
    tone: spineTone(spine),
    title: spine.error ?? spine.error_description ?? '',
    ok: spine.error === null,
  }
}

function baseChip(base: BaseStatus): HealthChip {
  return {
    id: 'base',
    label: 'BASE',
    value: base.alive ? 'Alive' : 'Stale',
    tone: base.alive ? 'positive' : 'negative',
    title: base.error ?? '',
    // The base has no service to fail, so `error` stays null even when the drive
    // controller has gone quiet — aliveness (a recent cmd_vel_out/odom sample) is
    // the only real reachability signal it has. A green dot over a "Stale" chip
    // would read as "the base is fine", which is exactly the wrong thing to say
    // about a base that stopped publishing.
    ok: base.error === null && base.alive,
  }
}

export function healthChips(platform: PlatformStatus): HealthChip[] {
  const chips: HealthChip[] = Object.values(platform.arms).map(armChip)
  if (platform.spine !== null) chips.push(spineChip(platform.spine))
  if (platform.base !== null) chips.push(baseChip(platform.base))
  return chips
}

export function showPlatformPanel(platform: PlatformStatus): boolean {
  return Object.keys(platform.arms).length > 1 || platform.spine !== null || platform.base !== null
}

/**
 * Whether the COLLECT route's standalone, parameterless RobotRecovery should render.
 *
 * True only for a genuine single-arm rig (fr3_droid), whose backend resolves the
 * bare `/api/v1/robot/{recover,gravity-comp}` request via resolve_arm_namespace().
 * An EMPTY registry (0 arms — e.g. the platform fetch failing) must NOT fall back to
 * this: that would render a parameterless button that 404s outright on a rig that
 * actually has multiple arms declared. Failure fails closed, not open.
 */
export function showStandaloneRobotRecovery(platform: PlatformStatus): boolean {
  return Object.keys(platform.arms).length === 1
}

export function showInferenceNav(platform: PlatformStatus): boolean {
  return platform.inference_enabled
}

export function chipClassName(tone: ChipTone): string {
  return clsx('rounded-sm px-3 py-2 text-sm font-bold', {
    'bg-positive text-black': tone === 'positive',
    'bg-critical-lemon text-black': tone === 'warning',
    'bg-negative text-white': tone === 'negative',
    'bg-franka-blue-500 text-white': tone === 'neutral',
  })
}

export function armCardModel(arm: ArmStatus): {
  name: string
  state: string
  source: string
  tone: ChipTone
  error: string | null
  canEngage: boolean
  canStop: boolean
} {
  return {
    name: arm.name,
    state: arm.coordinator_state,
    source: arm.mux_source,
    tone: armTone(arm),
    error: arm.error,
    // Engage truth table, stated as what engaging can't achieve rather than as a state
    // allowlist: UNKNOWN is refused by the backend, and a FOLLOWING arm that already has
    // the VR source selected is the one genuine no-op. Every other combination makes real
    // progress — including FOLLOWING with mux_source idle, which is exactly the state a
    // backend restart leaves behind (the startup reset forces every mux to idle while the
    // coordinators keep following). The backend handles it: the engage sequence appends
    // only the select_vr step it still needs.
    canEngage: arm.coordinator_state !== 'UNKNOWN' && !(arm.coordinator_state === 'FOLLOWING' && arm.mux_source === 'vr'),
    // stop_arm has NO state precondition on the backend (transition_to_idle is a no-op when
    // already IDLE), so Stop must stay available in every state, including UNKNOWN — that is
    // exactly when the operator most needs the control.
    canStop: true,
  }
}

export function spineCardModel(spine: SpineStatus): { state: string; heightMm: string; tone: ChipTone; error: string | null } {
  return {
    state: spine.state,
    heightMm: spine.position_mm === null ? '—' : `${spine.position_mm.toFixed(1)} mm`,
    tone: spineTone(spine),
    // Matches spineChip's title: error first, then error_description — a reachable
    // spine can still be reporting a fault, and that must surface on the card too,
    // not only in the "ROS unreachable" split-brain case.
    error: spine.error ?? spine.error_description,
  }
}

/** Arm names in registry order — JSON object key order preserves the backend's order. */
export function engageAllOrder(platform: PlatformStatus): string[] {
  return Object.keys(platform.arms)
}

/**
 * The `arm` value RobotRecovery must post for `name`, or null when it must be omitted.
 *
 * Single-arm rigs (fr3_droid) keep today's parameterless payload: the backend's
 * resolve_arm_namespace() resolves the only declared arm. Multi-arm rigs must name
 * the arm — the backend 404s a bare request there.
 */
export function robotRecoveryArm(platform: PlatformStatus, name: string): string | null {
  return Object.keys(platform.arms).length > 1 ? name : null
}

export function baseCardModel(base: BaseStatus): { alive: boolean; ageLabel: string; tone: ChipTone; error: string | null } {
  const ages = [base.last_twist_age_s, base.last_odom_age_s].filter((age): age is number => age !== null)
  const ageLabel = ages.length === 0 ? 'no data' : `${Math.min(...ages).toFixed(2)} s`

  return {
    alive: base.alive,
    ageLabel,
    tone: base.alive ? 'positive' : 'negative',
    error: base.error,
  }
}

/**
 * The body shape a platform action route can return, in either of two failure forms:
 * a normalized non-2xx HTTP error (`{error: {detail}}` — arm-action, spine-action,
 * robot-recover and robot-gravity-comp all rewrap FastAPI's raw `{detail}` body into
 * this, since that raw body carries no `status` field of its own to key off), or a
 * 2xx `UnitActionResponse` whose multi-step sequence failed partway (`status:
 * 'error'`, with `message` naming the failing step).
 */
export type ActionResult = { status?: string; message?: string; error?: string | { detail?: string } }

/** The user-facing error string for one action's response body, or null on success/in-flight. */
export function actionErrorMessage(result: ActionResult | null | undefined): string | null {
  if (!result) return null
  // `error` as a bare string is the older hand-rolled form still used by
  // /api/follower-reset, which composes its own operator-facing sentences rather than
  // relaying a backend detail. Both shapes reach the same shared TeleoperationActions
  // fetcher, so both have to be understood here or one of them gets swallowed.
  if (typeof result.error === 'string') return result.error || null
  if (result.error?.detail) return result.error.detail
  if (result.status === 'error') return result.message ?? 'Request failed'
  return null
}
