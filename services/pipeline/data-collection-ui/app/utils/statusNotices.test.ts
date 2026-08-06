import { describe, expect, it } from 'vitest'

import { controlModeNotice, workflowStopNotice } from './statusNotices'

describe('controlModeNotice', () => {
  it('says nothing while control is available', () => {
    expect(controlModeNotice(true, null)).toBeNull()
    // A stale message left over from an earlier outage must not resurrect the banner.
    expect(controlModeNotice(true, 'Startup idle reset unconfirmed on left')).toBeNull()
  })

  it('surfaces the sticky startup-reset message verbatim', () => {
    const notice = controlModeNotice(
      false,
      "Startup idle reset unconfirmed for arm 'left'; control acquisition is unavailable",
    )
    expect(notice).not.toBeNull()
    expect(notice!.detail).toBe("Startup idle reset unconfirmed for arm 'left'; control acquisition is unavailable")
  })

  it('surfaces a mixed-mux message verbatim', () => {
    expect(controlModeNotice(false, 'Arms disagree: left=vr, right=idle')!.detail).toBe(
      'Arms disagree: left=vr, right=idle',
    )
  })

  it('still shows the banner when the backend gives no reason', () => {
    // "Unavailable and we can't say why" beats silence: the operator otherwise just
    // sees buttons that do nothing.
    expect(controlModeNotice(false, null)!.detail).toBe('The backend cannot take control of the arms right now.')
    expect(controlModeNotice(false, '   ')!.detail).toBe('The backend cannot take control of the arms right now.')
    expect(controlModeNotice(false, undefined)!.title).toBe('Control unavailable')
  })
})

describe('workflowStopNotice', () => {
  it('says nothing when the workflow did not stop on its own', () => {
    expect(workflowStopNotice(null)).toBeNull()
    expect(workflowStopNotice(undefined)).toBeNull()
    expect(workflowStopNotice('')).toBeNull()
    expect(workflowStopNotice('  ')).toBeNull()
  })

  it("relays the backend's stop reason, which names the arm that dropped", () => {
    const reason =
      "Teleoperation stopped: controller coordinator 'right' dropped to IDLE, so the whole workflow was forced back to IDLE."
    const notice = workflowStopNotice(reason)
    expect(notice!.title).toBe('Workflow stopped')
    expect(notice!.detail).toBe(reason)
  })
})
