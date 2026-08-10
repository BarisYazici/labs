"""ROS-free spine-lift jog state machine for the fr3_mobile_duo stack.

franka_spine_server exposes ONLY an absolute-position action
(franka_spine_msgs/action/MoveAbsolute, position in METRES) and it REJECTS a new
goal while a motion is in progress. A continuous stick jog therefore has to be:

    issue one short lookahead goal -> wait for it -> issue the next
    release or reverse -> cancel (which calls halt_motion() upstream)

All of that decision logic lives here, free of rclpy, so it can be unit tested.
The node (vr_teleop_node.py) only translates the returned LiftCommand into an
action call.

Four layers, smallest first:

``LiftJogController``
    stick -> LiftCommand ("goal" / "cancel" / "none"). Pure arithmetic.
``LiftGoalTracker``
    the in-flight goal's lifecycle (IDLE / PENDING / ACTIVE / CANCELLING) plus a
    fail-open watchdog. Pure state; no I/O, no clocks of its own.
``LiftJogDriver``
    the two of them wired to injected send/cancel callables, plus the accounting
    that keeps at most ONE goal request on the wire at a time.
``LiftJogWorker``
    a dedicated thread that owns the whole thing, fed by a single-slot mailbox.
    This is the only lift code the 15 Hz tick thread touches.

WHY THE TICK THREAD MUST NEVER BLOCK (2026-08-06). franka_vr publishes BOTH arms'
follower targets AND the mobile base's cmd_vel from one timer callback. Each arm's
joint_follower_controller faults with "target joint states stale" once a target's
header stamp is older than max_time_diff (0.5 s), and the TMR base trips
"cartesian_motion_generator_velocity_discontinuity" on a frozen-then-jumping
command stream. So any single blocking call on the tick thread does not degrade
the lift -- it drops both arms into FAULT_HOLD and reflex-stops the base.

WHY A THREAD AND NOT JUST "async calls" (2026-08-10, real hardware). The 707a5a7
version ran LiftJogDriver.tick ON the tick thread on the grounds that
send_goal_async / cancel_goal_async only publish a request and return. That is true
of rclpy's own bookkeeping and false of what is underneath it: both take
ActionClient._lock and then issue a RELIABLE DDS request write, and the real spine
server blocks inside its execute callback for the entire physical motion (the TMR
motion HTTP POST does not return until the lift arrives; motion_http_timeout is
180 s). A server that is not servicing requests means unacknowledged samples, a
full writer history and a write that blocks -- on the 15 Hz thread. Measured on the
robot: cancel at t+0.00, both arms stale-faulted by t+1.0, base reflex at t+1.5.
There is no way to bound rclpy/DDS latency from the caller, so the tick thread is
taken out of that path entirely: it calls LiftJogWorker.submit, which writes one
tuple under a lock held for a few instructions and returns. EVERY call that can
reach DDS happens on the worker thread, where seconds cost nothing.
"""
from dataclasses import dataclass
import math
import threading


@dataclass(frozen=True)
class LiftCommand:
    """What the node should do this tick.

    kind == "goal"   -> send MoveAbsolute(position=position, velocity=velocity, ...)
    kind == "cancel" -> cancel the in-flight goal (upstream halts the motion)
    kind == "none"   -> do nothing
    """

    kind: str
    position: float = 0.0   # metres
    velocity: float = 0.0   # m/s


NO_COMMAND = LiftCommand('none', 0.0, 0.0)
CANCEL_COMMAND = LiftCommand('cancel', 0.0, 0.0)


def _shape(value, deadzone: float) -> float:
    """Deadzone + rescale, returning 0.0 for anything unusable."""
    try:
        v = float(value)
    except (TypeError, ValueError):
        return 0.0
    if not math.isfinite(v):
        return 0.0
    v = max(-1.0, min(1.0, v))
    magnitude = abs(v)
    if magnitude < deadzone or deadzone >= 1.0:
        return 0.0
    return math.copysign((magnitude - deadzone) / (1.0 - deadzone), v)


class LiftJogController:
    """Left-stick-Y -> incremental MoveAbsolute goals, with cancel on release/reversal."""

    def __init__(
        self,
        deadzone: float = 0.3,
        #  One jog step. With velocity 0.05 m/s and accel/decel 0.2 m/s^2 a 0.05 m
        #  trapezoid takes ~1.25 s (0.25 s ramp up, 0.75 s cruise, 0.25 s ramp down),
        #  so the jog advances ~0.04 m/s while the stick is held. command_period_s is
        #  NOT the binding rate -- the goal's own duration is, because the server
        #  rejects a new goal until the current one finishes.
        lookahead_m: float = 0.05,
        min_velocity: float = 0.005,
        max_velocity: float = 0.05,
        min_position_m: float = 0.0,
        max_position_m: float = 0.5,
        command_period_s: float = 0.2,
    ) -> None:
        if not 0.0 <= deadzone < 1.0:
            raise ValueError('deadzone must be in [0.0, 1.0)')
        if not (math.isfinite(lookahead_m) and lookahead_m > 0.0):
            raise ValueError('lookahead_m must be finite and positive')
        if not (0.0 < min_velocity <= max_velocity):
            raise ValueError('require 0 < min_velocity <= max_velocity')
        if not min_position_m < max_position_m:
            raise ValueError('require min_position_m < max_position_m')
        if command_period_s < 0.0:
            raise ValueError('command_period_s must be >= 0')

        self._deadzone = deadzone
        self._lookahead_m = lookahead_m
        self._min_velocity = min_velocity
        self._max_velocity = max_velocity
        self._min_position_m = min_position_m
        self._max_position_m = max_position_m
        self._command_period_s = command_period_s

        self._direction = 0
        self._last_goal_at = -math.inf

    def reset(self) -> None:
        self._direction = 0
        self._last_goal_at = -math.inf

    def allow_retry(self) -> None:
        """Un-spend the command_period_s slot that ``update`` just consumed.

        ``update`` stamps ``_last_goal_at`` when it RETURNS a goal, i.e. it assumes
        the caller managed to send it. When the send does not happen (no action
        server yet), the jog would otherwise stall for a whole command period for
        no reason. Separate from ``reset`` on purpose: the ramp direction must
        survive, only the rate limit is cleared.
        """
        self._last_goal_at = -math.inf

    def update(self, axis, current_position, goal_active: bool, enabled: bool, now: float):
        deflection = _shape(axis, self._deadzone)
        direction = 0 if deflection == 0.0 else (1 if deflection > 0.0 else -1)

        #  Gate: outside the operating state, or a stale Quest link. Cancel first,
        #  then forget the ramp so a re-enable starts clean.
        if not enabled:
            self.reset()
            return CANCEL_COMMAND if goal_active else NO_COMMAND

        #  Released.
        if direction == 0:
            self._direction = 0
            return CANCEL_COMMAND if goal_active else NO_COMMAND

        #  Reversed while a goal is running -> stop it; the next tick (once the
        #  cancel has landed and goal_active is False) issues the opposite goal.
        if goal_active and self._direction != 0 and direction != self._direction:
            self._direction = direction
            self._last_goal_at = -math.inf
            return CANCEL_COMMAND

        self._direction = direction

        #  A goal is already running in this direction: upstream would reject a new
        #  one, so simply wait for it.
        if goal_active:
            return NO_COMMAND

        if current_position is None:
            return NO_COMMAND
        try:
            position = float(current_position)
        except (TypeError, ValueError):
            return NO_COMMAND
        if not math.isfinite(position):
            return NO_COMMAND

        if now - self._last_goal_at < self._command_period_s:
            return NO_COMMAND

        target = position + direction * self._lookahead_m
        target = max(self._min_position_m, min(self._max_position_m, target))
        if abs(target - position) < 1e-6:
            #  Already at the soft limit in this direction.
            return NO_COMMAND

        velocity = self._min_velocity + abs(deflection) * (self._max_velocity - self._min_velocity)
        self._last_goal_at = now
        return LiftCommand('goal', target, velocity)


IDLE = 'idle'
PENDING = 'pending'          # send_goal_async issued, server has not answered yet
ACTIVE = 'active'            # accepted; the spine is moving
CANCELLING = 'cancelling'    # cancel issued; the spine is STILL busy until the result

#  How long the tracker may sit in a non-IDLE state without the server answering
#  before it force-releases the jog. FAIL-OPEN on purpose: a wedged, restarted or
#  killed spine action server must not disable the lift for the rest of the session,
#  and there is nothing else to time this out -- every call on this path is async, so
#  a lost response is otherwise silent forever. Sized well clear of the longest LEGAL
#  goal, which is lookahead_m / min_velocity = 0.05 m / 0.005 m/s = 10 s on the
#  fr3_mobile_duo config (a normal full-deflection goal is ~1.25 s), so it never fires
#  during ordinary jogging.
DEFAULT_GOAL_TIMEOUT_S = 15.0

#  begin_cancel outcomes.
CANCEL_NOTHING = 'nothing'    # idle, or a cancel is already in flight -> do nothing
CANCEL_NOW = 'now'            # caller must call cancel_goal_async() on the handle
CANCEL_DEFERRED = 'deferred'  # goal not acknowledged yet; cancel it on acceptance


class LiftGoalTracker:
    """Lifecycle of the ONE MoveAbsolute goal this module keeps in flight.

    Replaces the three loose booleans the node used to carry, and fixes the bug they
    encoded: the old ``_cancel_lift_goal`` dropped the goal handle the instant it
    asked for a cancel, so ``goal_active`` went False while the spine was still
    decelerating. With the stick still deflected the state machine then re-armed
    every tick and fired a fresh goal into a server that was still busy -- 15 goal
    requests per second, each answered with "spine goal rejected" (seen in the
    franka-vr log next to every cancel). CANCELLING is the missing state: upstream
    only accepts the next goal once the RESULT lands, so that is when we go IDLE.

    Not thread-safe by itself. The node serialises every entry point under its
    single lift lock.
    """

    def __init__(self, goal_timeout_s: float = DEFAULT_GOAL_TIMEOUT_S) -> None:
        if not (math.isfinite(goal_timeout_s) and goal_timeout_s > 0.0):
            raise ValueError('goal_timeout_s must be finite and positive')
        self._goal_timeout_s = goal_timeout_s
        self._state = IDLE
        self._since = -math.inf
        self._cancel_when_accepted = False

    @property
    def state(self) -> str:
        return self._state

    def is_idle(self) -> bool:
        return self._state == IDLE

    def reset(self) -> None:
        self._state = IDLE
        self._since = -math.inf
        self._cancel_when_accepted = False

    def busy(self, now: float) -> bool:
        """Is the spine holding a goal we must not send a new one into?

        Also the watchdog tick: a non-IDLE state older than goal_timeout_s is
        abandoned here. Pure comparison -- no clock read, no I/O.
        """
        if self._state == IDLE:
            return False
        try:
            age = float(now) - self._since
        except (TypeError, ValueError):
            return True
        if math.isfinite(age) and age > self._goal_timeout_s:
            self.reset()
            return False
        return True

    def begin_send(self, now: float) -> bool:
        """IDLE -> PENDING. False when something is already in flight."""
        if self._state != IDLE:
            return False
        self._state = PENDING
        self._since = now
        self._cancel_when_accepted = False
        return True

    def on_accepted(self, now: float) -> bool:
        """PENDING -> ACTIVE (or straight to CANCELLING).

        Returns True when the caller must cancel this goal right now. Two ways in:
        the operator released or reversed while the goal was un-acknowledged (a
        released stick must not be followed by a goal that starts moving anyway), or
        the acceptance arrived after the watchdog already gave up on it -- an orphan
        we are no longer tracking must not be left driving the spine.
        """
        if self._state != PENDING:
            return True
        cancel_now = self._cancel_when_accepted
        self._cancel_when_accepted = False
        self._state = CANCELLING if cancel_now else ACTIVE
        self._since = now
        return cancel_now

    def begin_cancel(self, now: float) -> str:
        """Ask to stop the current goal. Idempotent: repeat calls are CANCEL_NOTHING.

        Idempotence is what keeps a held-then-released stick from turning into a
        cancel storm: the state machine keeps returning CANCEL_COMMAND for as long
        as the goal counts as active, which is now the whole CANCELLING window.
        """
        if self._state == PENDING:
            self._cancel_when_accepted = True
            return CANCEL_DEFERRED
        if self._state != ACTIVE:
            return CANCEL_NOTHING
        self._state = CANCELLING
        self._since = now
        return CANCEL_NOW

    def on_finished(self) -> None:
        """Terminal: result received, goal rejected, or the send/cancel call failed."""
        self.reset()


class LiftJogDriver:
    """The lift's whole decision path, with the rclpy calls injected.

    ``send_goal(position, velocity) -> bool`` and ``cancel_goal() -> bool`` are the
    only I/O -- in the node they resolve to one ``ActionClient.send_goal_async`` and
    one ``ClientGoalHandle.cancel_goal_async``. They MAY BLOCK for as long as the
    action server likes (see the module docstring); ``LiftJogWorker`` is what keeps
    that off the publishing thread. They return False when the call could not be made
    at all (no server yet, handle already gone), in which case the tracker is released
    so the next tick can retry rather than wedging in PENDING.

    ``tick`` is O(1) in decisions: at most one send OR one cancel, never a loop.

    AT MOST ONE GOAL REQUEST ON THE WIRE (2026-08-10). The tracker's fail-open
    watchdog releases the JOG when the server does not answer, which is right -- but
    on the real spine "does not answer" is the normal case, not a fault: goals
    serialise behind a blocking execute callback and acceptances were observed 17 s
    after the request, i.e. past the 15 s goal_timeout_s. Left to itself the watchdog
    then hands the state machine back to the operator, who is still holding the
    stick, and a SECOND request goes out while the first is still queued at the
    server -- one stale increment per watchdog period, all of them computed from a
    position the lift left long ago, and none of them cancellable (the TMR firmware
    acknowledges a cancel but cannot stop the motion). ``_outstanding`` counts
    requests that have been sent and not yet resolved (accepted-then-finished,
    rejected, or failed) and blocks the send outright, so a held stick simply
    re-computes its increment from the newest position on the next tick instead of
    queueing the old one. The bound is structural, not a heuristic: it also makes it
    impossible for two goal responses to be in flight and be mis-attributed to each
    other. ``on_server_lost`` is the release valve for the one case the count cannot
    resolve by itself -- a server that will never answer because it is gone.
    """

    def __init__(
        self,
        controller: LiftJogController,
        send_goal,
        cancel_goal,
        goal_timeout_s: float = DEFAULT_GOAL_TIMEOUT_S,
    ) -> None:
        self._controller = controller
        self._send_goal = send_goal
        self._cancel_goal = cancel_goal
        self._tracker = LiftGoalTracker(goal_timeout_s)
        self._position = None
        self._outstanding = 0

    @property
    def tracker(self) -> LiftGoalTracker:
        return self._tracker

    @property
    def outstanding_requests(self) -> int:
        """Goal requests published and not yet resolved. Never more than 1."""
        return self._outstanding

    def is_idle(self) -> bool:
        return self._tracker.is_idle()

    @property
    def position(self):
        """Last known spine position [m], or None before the first reading."""
        return self._position

    def set_position(self, position) -> None:
        """Feed a fresh spine position (action feedback at 10 Hz, or the 2 Hz poll)."""
        try:
            value = float(position)
        except (TypeError, ValueError):
            return
        if math.isfinite(value):
            self._position = value

    def reset(self) -> None:
        self._controller.reset()
        self._tracker.reset()

    def tick(self, axis, enabled: bool, now: float) -> LiftCommand:
        """One tick. Returns the LiftCommand that was acted on (for tests/telemetry)."""
        #  busy() also expires a goal the server never answered, so a dead spine
        #  cannot leave the jog permanently "busy".
        busy = self._tracker.busy(now)
        command = self._controller.update(axis, self._position, busy, enabled, now)

        if command.kind == 'goal':
            if self._outstanding:
                #  A previous request is still unanswered (the watchdog released the
                #  jog, the server has not). Drop THIS increment rather than queue it:
                #  the next tick recomputes it from the newest position.
                self._controller.allow_retry()
                return NO_COMMAND
            if not self._tracker.begin_send(now):
                #  Unreachable while busy() and begin_send() agree; belt and braces.
                return NO_COMMAND
            if not self._send_goal(command.position, command.velocity):
                self._tracker.on_finished()
                #  The send never happened, so do not make the operator wait out a
                #  command period before the next attempt.
                self._controller.allow_retry()
            else:
                self._outstanding += 1
        elif command.kind == 'cancel':
            decision = self._tracker.begin_cancel(now)
            if decision == CANCEL_NOW and not self._cancel_goal():
                #  No handle to cancel: nothing is running, so release the state
                #  rather than sit in CANCELLING until the watchdog.
                self._tracker.on_finished()

        return command

    #  ---- lifecycle events, fed in from the node's action callbacks ----

    def on_goal_accepted(self, now: float) -> bool:
        """True => the caller must cancel this goal immediately (released/reversed)."""
        return self._tracker.on_accepted(now)

    def on_goal_finished(self) -> None:
        """Result received, goal rejected, or the goal request itself failed.

        This is the ONLY thing that frees the next request -- including for a goal the
        watchdog already stopped tracking, whose result still lands eventually.
        """
        if self._outstanding > 0:
            self._outstanding -= 1
        self._tracker.on_finished()

    def on_server_lost(self) -> None:
        """The action server disappeared: nothing will ever resolve the request.

        The fail-open of last resort, and the reason _outstanding can be a hard block
        rather than a timeout: while the server is THERE, a request is always answered
        eventually (up to the spine's 180 s motion_http_timeout), and while it is not,
        this fires from the 2 Hz graph-query poll. A restarted or killed spine must
        never disable the lift for the rest of the session.

        Also the recovery for an action call that raised instead of going out: same
        situation, nothing on the wire and nothing coming back.
        """
        self._outstanding = 0
        self.reset()


class LiftJogWorker:
    """Runs one lift step per submission, on its own thread.

    The tick thread calls ``submit`` and nothing else. ``submit`` takes a lock that is
    only ever held for a tuple swap -- never across ``sink``, never across anything
    that can reach rclpy or DDS -- so it cannot be delayed by a slow action server.

    SINGLE SLOT, NEWEST WINS. While the worker sits inside a send that the spine is
    taking seconds to answer, the tick thread keeps submitting at 15 Hz. Queueing
    those would hand the worker a backlog of inputs describing a stick position and a
    lift position that are both long gone; the mailbox holds ONE, so the worker always
    resumes on the operator's current intent. This is the transport-level half of the
    same "no stale increments" rule ``LiftJogDriver._outstanding`` enforces for goals.
    """

    def __init__(self, sink, on_error=None, name: str = 'lift-jog',
                 idle_period_s: float = 0.5) -> None:
        if not (math.isfinite(idle_period_s) and idle_period_s > 0.0):
            raise ValueError('idle_period_s must be finite and positive')
        self._sink = sink
        self._on_error = on_error
        self._name = name
        self._idle_period_s = float(idle_period_s)
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._pending = None
        self._thread = None
        self._dropped = 0

    @property
    def dropped(self) -> int:
        """Submissions superseded before the worker got to them (server latency)."""
        with self._lock:
            return self._dropped

    def submit(self, axis, enabled, now) -> None:
        """Hand one tick's input to the worker. CALLED ON THE 15 Hz TICK THREAD.

        Everything this does is a tuple build, a lock/unlock and an Event.set. No
        rclpy, no rmw graph query, no future, no DDS write, no unbounded wait.
        """
        with self._lock:
            if self._pending is not None:
                self._dropped += 1
            self._pending = (axis, enabled, now)
        self._wake.set()

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name=self._name, daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 2.0) -> None:
        """Shutdown only. Never called from the tick thread."""
        self._stop.set()
        self._wake.set()
        thread, self._thread = self._thread, None
        if thread is not None:
            thread.join(timeout)

    def run_pending(self) -> bool:
        """Run the newest submission, if any. True when one ran. Worker thread only."""
        with self._lock:
            item, self._pending = self._pending, None
        if item is None:
            return False
        try:
            self._sink(*item)
        except Exception as exc:  # noqa: BLE001 - a spine fault must not kill the thread
            if self._on_error is not None:
                self._on_error(exc)
        return True

    def _run(self) -> None:
        while not self._stop.is_set():
            #  Timed wait, not a bare wait: stop() must be honoured even if the tick
            #  thread has gone quiet, and a missed set() can only cost one period.
            self._wake.wait(self._idle_period_s)
            self._wake.clear()
            while not self._stop.is_set() and self.run_pending():
                pass
