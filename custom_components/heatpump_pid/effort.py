"""Effort-based setpoint controller.

Some units read their own return-air sensor several degrees off (the office
TCL reads ~4 °C warm in heat), so anything built on "setpoint minus unit
temperature" is built on sand. This controller never looks at the unit's own
temperature. It uses only:

* the room sensor (e.g. a Mysa), and
* what the compressor is actually doing: electrical power if we have it,
  compressor frequency otherwise. We call that the *effort*, 0..1 of the
  most we've seen.

It is a cascade:

    outer loop:  room PI  ->  effort target u (0..1)
    inner loop:  setpoint += rate * (u - measured effort) * dt

The inner loop only ever nudges the setpoint, so the unit is never asked to
ramp hard. Near target the outer loop settles on the effort that just holds
the room, and the inner loop finds the lowest setpoint that gives it. When the
unit is already at its lowest running effort and the room still warms, the
setpoint stops falling (no wind-up); if the room gets clearly too warm the
unit is switched off, and restarted once the room has drifted back.
"""

from __future__ import annotations

from dataclasses import asdict
import math

from .controller import (
    MODES,
    R_DEFROST,
    R_IDLE,
    R_MIN_OFF,
    R_MIN_RUN,
    R_PID,
    R_TOO_COOL,
    R_TOO_WARM,
    R_WAIT_RESTART,
    Decision,
    SetpointController,
    UnitState,
)

STRATEGY_EFFORT = "effort"
STRATEGY_DEMAND = "demand"

R_STARTING = "starting"

STEADY_S = 600.0  # a run counts as settled after this long
START_NUDGE_S = 600.0  # asked to start but still off this long: raise setpoint
# Soft start. After a long off the unit's own sensor has cooled, so the setpoint
# that holds the room once it's warm makes it run hard (400-500 W) for the first
# half hour. Start lower and ramp up as it warms. The offset is learned from the
# effort in that first half hour; no unit temperature involved.
RAMP_S = 1800.0
COLD_OFF_S = 1800.0  # off this long counts as a fully cold start
RAMP_LEARN_FROM_S = 300.0
RAMP_LEARN_TO_S = 1500.0  # the unit keeps the level it picked at start this long
# The ramp only moves up while the room still needs heat: below target and not
# already warming. Otherwise it holds, so a warming room isn't pushed further.
RAMP_HOLD_TREND = 0.3  # °C/h toward target
TREND_WINDOW_S = 900.0
OFFSET_STEP = 0.5
MAX_START_OFFSET = 6.0
# Sanity caps on what's learned, relative to the target. The office unit runs
# at its lowest power with the setpoint ~1-3.5 °C above the room; anything
# learned far above that came from the room being warm, not from the unit.
MAX_STOP_ABOVE_TARGET = 2.5
MAX_HOLD_ABOVE_TARGET = 3.5
# Overshoot control. The room lags the unit by ~20 minutes, so by the time it
# reaches target the heat already on its way carries it well past.
EFFORT_KD = 0.6  # effort removed per °C/h the room is moving toward (past) target
UNWIND = 3.0  # integral falls this many times faster than it rises
# Units step between a few discrete power levels. Once the unit has stepped up,
# more than this above the hold setpoint only winds the setpoint up.
MAX_SP_ABOVE_HOLD = 2.5


class EffortController(SetpointController):
    """Room PI to effort target, setpoint integrator to effort."""

    strategy = STRATEGY_EFFORT

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self._effort: float | None = None
        self._sp: float | None = None  # continuous setpoint, before quantising
        self._start_at: float | None = None  # when we asked for a start
        self._want_off = False
        self._self_stopped = False  # it stopped by itself, not because we parked it
        self._off_s_last: float | None = None  # how long the last off lasted
        self._bias0 = 0.0  # soft-start offset at the start of this run
        self._ramp_eff: list[float] = []
        self._ramp_pos = 0.0  # 0 at the start of a soft start, 1 when done
        self._ramp_moving = False
        self._ramp_room0: float | None = None
        self._learned_start = False
        self._room_hist: list[tuple[float, float]] = []
        self.room_trend: float | None = None  # °C/h, toward target positive
        self.last_effort_target: float | None = None

    def reset(self) -> None:
        super().reset()
        self._effort = None
        self._sp = None
        self._start_at = None
        self._want_off = False
        self._self_stopped = False
        self._off_s_last = None
        self._bias0 = 0.0
        self._ramp_eff = []
        self._ramp_pos = 0.0
        self._ramp_moving = False
        self._room_hist = []
        self.room_trend = None

    def restore(self, integral: float | None, mode: str | None) -> None:
        super().restore(integral, mode)
        self.integral = max(0.0, min(1.0, self.integral))

    @property
    def effort(self) -> float | None:
        return self._effort

    @property
    def internal_setpoint(self) -> float | None:
        return self._sp

    @property
    def start_bias(self) -> float:
        """Soft-start offset in force right now."""
        return self._bias0 * (1.0 - self._ramp_pos)

    @property
    def ramp_holding(self) -> bool:
        return self._bias0 > 0 and not self._ramp_moving

    def _trend(self, now: float, room: float) -> float | None:
        """Room trend in °C/h over the last ~15 minutes."""
        self._room_hist.append((now, room))
        while len(self._room_hist) > 2 and now - self._room_hist[1][0] >= TREND_WINDOW_S:
            self._room_hist.pop(0)
        t0, r0 = self._room_hist[0]
        if now - t0 < TREND_WINDOW_S * 0.66:
            return None
        return (room - r0) / ((now - t0) / 3600.0)

    def _cold_bias(self, ml, off_s: float | None) -> float:
        cold = 1.0 if off_s is None else max(0.0, min(1.0, off_s / COLD_OFF_S))
        return ml.start_offset * cold

    @staticmethod
    def _clamp_learned(ml, target: float, s: int) -> None:
        if ml.stop_setpoint is not None and s * (ml.stop_setpoint - target) > MAX_STOP_ABOVE_TARGET:
            ml.stop_setpoint = target + s * MAX_STOP_ABOVE_TARGET
        if ml.hold_setpoint is not None and s * (ml.hold_setpoint - target) > MAX_HOLD_ABOVE_TARGET:
            ml.hold_setpoint = target + s * MAX_HOLD_ABOVE_TARGET

    def _learn_start(self, ml) -> None:
        """Learn the start offset from how hard it ran in the first 25 minutes."""
        self._learned_start = True
        if len(self._ramp_eff) >= 5 and ml.min_effort > 0:
            mean = sum(self._ramp_eff) / len(self._ramp_eff)
            if mean > ml.min_effort + 0.12:
                ml.start_offset = min(MAX_START_OFFSET, ml.start_offset + OFFSET_STEP)
        self._ramp_eff = []

    def _end_ramp(self) -> None:
        self._bias0 = 0.0
        self._ramp_pos = 0.0
        self._ramp_eff = []

    # Never learn from the unit's own temperature.
    def _actual_demand(self, unit: UnitState, mode: str) -> float | None:
        return None

    def _measure(self, unit: UnitState) -> float | None:
        """Raw effort 0..1 from power (preferred) or compressor frequency."""
        lr = self.learned
        if unit.power is not None:
            lr.max_power = max(lr.max_power, float(unit.power))
            if lr.max_power >= 200:
                return max(0.0, min(1.0, unit.power / lr.max_power))
        if unit.hz is not None and lr.max_hz > 0:
            return max(0.0, min(1.0, unit.hz / lr.max_hz))
        return None

    def update(
        self,
        now: float,
        mode: str,
        target: float,
        room: float,
        unit: UnitState,
        forced_demand: float | None = None,
    ) -> Decision:
        p = self.params
        if mode not in MODES:
            raise ValueError(f"unsupported mode {mode}")
        if mode != self.mode:
            self.reset()
            self.mode = mode
        s = self._sign(mode)
        was_on = self._prev_on
        self._track_compressor(now, unit, mode)
        run_s, off_s = self.compressor_seconds(now)
        on = unit.compressor_on
        ml = self.learned.mode(mode)

        error = s * (target - room)
        self._clamp_learned(ml, target, s)
        trend = self._trend(now, room)
        self.room_trend = None if trend is None else s * trend
        eff_error = 0.0 if abs(error) < p.deadband else error - math.copysign(p.deadband, error)
        dt_s = 0.0 if self._last_t is None else max(0.0, min(now - self._last_t, 1800.0))
        dt_h = dt_s / 3600.0

        # Measured effort, smoothed: power jumps around within a run.
        raw = self._measure(unit)
        if not on:
            self._effort = 0.0 if on is False else self._effort
        elif raw is not None:
            if self._effort is None or not was_on or dt_s <= 0:
                self._effort = raw
            else:
                a = dt_s / (p.effort_tau_s + dt_s)
                self._effort += a * (raw - self._effort)
        effort = self._effort

        self._defrosting = self._detect_defrost(unit, room, mode, run_s)

        # Outer loop: room PID -> effort target. The D term acts on the room's
        # trend, so a room already warming toward target asks for less.
        p_term = p.effort_kp * eff_error
        d_term = -EFFORT_KD * self.room_trend if self.room_trend is not None else 0.0
        u_raw = p_term + self.integral + d_term
        u = max(0.0, min(1.0, u_raw))
        freeze = self._defrosting
        if (u_raw >= 1.0 and eff_error > 0) or (u_raw <= 0.0 and eff_error < 0):
            freeze = True
        if eff_error > 0 and d_term < 0 and u_raw < self.integral:
            freeze = True  # already heading to target: don't add more push

        too_far = error <= -(p.restart_hysteresis + p.hard_off_margin)
        reason = R_PID
        want_off = False

        if on:
            if not was_on:
                # A short natural off leaves the unit warm: no soft start then.
                short = self._off_s_last is not None and self._off_s_last < 600
                self._bias0 = 0.0 if short else self._cold_bias(ml, self._off_s_last)
                self._ramp_pos, self._ramp_eff, self._learned_start = 0.0, [], False
                self._ramp_room0 = room
            self._start_at = None
            self._self_stopped = False
            if self._bias0 > 0 and run_s is not None:
                if not self._learned_start:
                    if run_s >= RAMP_LEARN_TO_S:
                        self._learn_start(ml)
                    elif run_s >= RAMP_LEARN_FROM_S and raw is not None:
                        self._ramp_eff.append(raw)
                rising = self.room_trend is not None and self.room_trend > RAMP_HOLD_TREND
                if run_s < TREND_WINDOW_S and self._ramp_room0 is not None:
                    # Too early for a trend: any rise since the start (one 0.1 °C tick) holds it.
                    rising = rising or s * (room - self._ramp_room0) >= 0.1 - 1e-6
                self._ramp_moving = eff_error > 0 and not rising
                if self._ramp_moving and dt_s > 0:
                    self._ramp_pos = min(1.0, self._ramp_pos + dt_s / RAMP_S)
                if self._ramp_pos >= 1.0:
                    if not self._learned_start:
                        self._learn_start(ml)
                    self._end_ramp()
            if self._defrosting:
                reason = R_DEFROST
            elif too_far:
                # Room clearly past target. Give runs we asked for their minimum
                # time unless it's getting well out of hand.
                if (
                    self._run_requested
                    and run_s is not None
                    and run_s < p.min_run_s
                    and error > -(p.restart_hysteresis + p.hard_off_margin + 0.5)
                ):
                    reason = R_MIN_RUN
                else:
                    want_off = True
                    reason = R_TOO_WARM if s > 0 else R_TOO_COOL
                freeze = freeze or eff_error < 0
            if (
                not want_off
                and not self._want_off
                and run_s is not None
                and run_s >= STEADY_S
                and self._bias0 == 0
                and effort is not None
                and not self._defrosting
                and u < effort - 0.1
            ):
                # We're asking for less than it gives: that's its floor here.
                if ml.stop_setpoint is not None:
                    # Forget an old stop point slowly (~0.5 °C a day).
                    ml.stop_setpoint -= s * 0.02 * dt_h
                # Lowest effort this unit really runs at once settled.
                if ml.min_effort <= 0 or effort < ml.min_effort:
                    ml.min_effort = effort
                else:
                    ml.min_effort += 0.002 * (effort - ml.min_effort)
                # Setpoint that holds the room: where future starts begin.
                if self._sp is not None and abs(eff_error) < 0.2:
                    if ml.hold_setpoint is None:
                        ml.hold_setpoint = self._sp
                    else:
                        ml.hold_setpoint += 0.05 * (self._sp - ml.hold_setpoint)
        else:
            if off_s is not None:
                self._off_s_last = off_s
            if was_on and self._bias0 > 0:
                # Stopped itself while the ramp was climbing: we started too low.
                # (Stopping while held for a warming room is just a normal cycle.)
                if not self._want_off and self._ramp_moving:
                    ml.start_offset = max(0.0, ml.start_offset - OFFSET_STEP)
                self._end_ramp()
            elif (
                was_on
                and not self._want_off
                and self._sp is not None
                and not self._defrosting
                and eff_error > 0
            ):
                # It stopped by itself while the room still needed heat: our
                # setpoint went below what it will run at. Remember that floor.
                # (A stop with the room warm is just the unit being satisfied.)
                ml.stop_setpoint = self._sp
            if was_on and not self._want_off:
                self._self_stopped = True
            starting = self._start_at is not None
            warm = error <= -p.deadband  # room above target: it doesn't need heat
            natural = self._self_stopped and not starting and not too_far and not warm
            if natural and error < p.restart_hysteresis:
                # A natural low-load cycle: the unit stopped itself and will
                # restart by itself. Leave it in its mode at the same setpoint;
                # switching it off here only makes the next start harder.
                reason = R_WAIT_RESTART
                freeze = freeze or eff_error > 0
            elif off_s is not None and off_s < p.min_off_s and not starting and not self._self_stopped:
                want_off, reason, freeze = True, R_MIN_OFF, True
            elif not starting and (
                too_far or (error < p.restart_hysteresis and (not self._self_stopped or warm))
            ):
                # Includes a self-stop with the room warm: keep it off rather than
                # let it restart by itself at full power every few minutes.
                want_off = True
                reason = (R_TOO_WARM if s > 0 else R_TOO_COOL) if too_far else R_WAIT_RESTART
                freeze = freeze or eff_error > 0
            elif starting and error <= 0:
                # Room recovered before the compressor even started.
                want_off, reason = True, R_WAIT_RESTART
                self._start_at = None
            else:
                reason = R_STARTING
                if self._start_at is None:
                    self._start_at = now
                    if self._sp is None or self._want_off:
                        self._sp = ml.hold_setpoint if ml.hold_setpoint is not None else target + s * 1.0
                self._start_requested = True

        if want_off:
            self._start_requested = False
            self._start_at = None
            self._self_stopped = False

        # Inner loop: nudge the setpoint toward the effort target.
        if want_off:
            setpoint = p.min_setpoint if s > 0 else p.max_setpoint
        else:
            if self._sp is None:
                self._sp = ml.hold_setpoint if ml.hold_setpoint is not None else target + s * 1.0
            if self._defrosting:
                pass  # hold still; power and coil readings mean nothing now
            elif self._bias0 > 0 and on:
                pass  # soft start: the ramp moves the setpoint, not the effort loop
            elif on and effort is not None and dt_h > 0:
                de = u - effort
                at_min = de < 0 and ml.min_effort > 0 and effort <= ml.min_effort * 1.15
                at_max = de > 0 and effort >= 0.95
                if at_min:
                    de *= 0.25  # probe lower slowly; the stop point bounds it
                if not at_max:
                    self._sp += s * p.sp_rate * de * dt_h
                if at_min:
                    reason = R_IDLE if reason == R_PID else reason
            elif not on and self._start_at is not None and now - self._start_at > START_NUDGE_S and dt_h > 0:
                self._sp += s * p.sp_rate * 0.5 * dt_h  # coax a start
            if ml.hold_setpoint is not None and on and not self._defrosting:
                if error <= -p.deadband and s * (self._sp - ml.hold_setpoint) > 0:
                    # Room past target: drop straight back to the setpoint that
                    # holds it, instead of crawling down from a wound-up one.
                    self._sp = ml.hold_setpoint
                cap = ml.hold_setpoint + s * MAX_SP_ABOVE_HOLD
                # Only once it has stepped up: a unit still at its lowest level
                # needs the setpoint higher yet before it will.
                stepped_up = effort is not None and effort > ml.min_effort + 0.12
                if stepped_up and s * (self._sp - cap) >= 0:
                    self._sp = cap
                    if eff_error > 0:
                        freeze = True  # the unit is giving all it will
            # Don't sink below the point where it stops by itself.
            if ml.stop_setpoint is not None:
                floor = ml.stop_setpoint + s * p.setpoint_step
                self._sp = max(self._sp, floor) if s > 0 else min(self._sp, floor)
            self._sp = max(p.min_setpoint, min(p.max_setpoint, self._sp))
            if self._want_off:
                self._last_cmd = None  # leaving the off limit: jump, don't crawl
            if on and self._bias0 > 0:
                bias = self.start_bias
            elif not on and self._start_at is not None:
                bias = self._cold_bias(ml, off_s)
            else:
                bias = 0.0
            wanted = max(p.min_setpoint, min(p.max_setpoint, self._sp - s * bias))
            if bias > 0 and on and self._last_cmd is not None:
                # Ramping: only ever step toward the hold setpoint, and only while
                # the room still needs it. Holding keeps the last setpoint.
                setpoint = self._last_cmd
                if self._ramp_moving:
                    up = self._limit(wanted, toward=s)
                    if s * (up - self._last_cmd) > 0:
                        setpoint = up
            else:
                setpoint = self._limit(wanted, toward=s if bias > 0 and on else None)

        if not freeze and dt_h > 0:
            rate = p.effort_ki * (UNWIND if eff_error < 0 else 1.0)
            self.integral += rate * eff_error * dt_h
            self.integral = max(0.0, min(1.0, self.integral))

        self._last_t = now
        self._last_error = error
        self._last_cmd = setpoint
        self._last_demand = u
        self._want_off = want_off
        self._hard_off = want_off
        self.last_effort_target = u

        decision = Decision(
            setpoint=setpoint,
            demand=round(u, 3),
            reason=reason,
            error=round(error, 3),
            p=round(p_term, 3),
            i=round(self.integral, 3),
            d=round(d_term, 3),
            idle=round(ml.min_effort, 3),
            unit_off=want_off,
        )
        self.history.append(
            {
                "t": round(now, 1),
                "mode": mode,
                "target": target,
                "room": room,
                **{k: v for k, v in asdict(unit).items() if k != "unit_temp"},
                "setpoint": setpoint,
                "sp": None if self._sp is None else round(self._sp, 2),
                "effort": None if effort is None else round(effort, 3),
                "effort_target": round(u, 3),
                "bias": round(self.start_bias, 2),
                "trend": None if self.room_trend is None else round(self.room_trend, 2),
                "reason": reason,
                "i": decision.i,
            }
        )
        return decision
