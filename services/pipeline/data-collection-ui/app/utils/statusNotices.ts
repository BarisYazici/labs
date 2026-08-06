/**
 * Derivation of the two persistent operator notices COLLECT shows.
 *
 * Both are *persistent lines*, not toasts, on purpose: they describe a condition that is
 * still true (control acquisition is unavailable; the workflow stopped by itself), so an
 * operator who looks away for ten seconds must still be able to find out why the robot
 * isn't moving. A toast is the wrong shape for a state that outlives it.
 *
 * Kept as pure functions so the decision (show / don't show, and with what text) is unit
 * tested without a DOM.
 */

export type StatusNotice = {
  /** Short lead-in naming the condition. */
  title: string
  /** The backend's own explanation, verbatim — never paraphrased or swallowed. */
  detail: string
}

/**
 * The banner for `GET /api/v1/control-mode`'s `available: false`.
 *
 * `available: false` means the backend cannot currently take or hand over control of the
 * arms — a startup idle reset that never landed, a mux that stopped answering, or arms
 * whose muxes disagree (mixed). It is sticky: it stays false until the underlying reset
 * succeeds, and the `message` is the only place the reason exists. Until now nothing
 * rendered it, so the operator saw buttons that simply did nothing.
 *
 * A missing message still shows the banner: "unavailable and we can't say why" is
 * strictly more useful than silence.
 */
export function controlModeNotice(available: boolean, message: string | null | undefined): StatusNotice | null {
  if (available) return null
  return {
    title: 'Control unavailable',
    detail: message?.trim() || 'The backend cannot take control of the arms right now.',
  }
}

/**
 * The line for a workflow that stopped on its own.
 *
 * One controller coordinator dropping out of FOLLOWING forces the whole workflow (both
 * arms, and with it any running recording) down — by design on a duo rig, where one arm
 * losing its controller must not leave the other one following. The UI used to show only
 * the *effect*: buttons quietly reverting to "Start teleoperation" mid-session.
 */
export function workflowStopNotice(reason: string | null | undefined): StatusNotice | null {
  if (!reason?.trim()) return null
  return { title: 'Workflow stopped', detail: reason.trim() }
}
