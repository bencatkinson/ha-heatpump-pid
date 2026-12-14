"""A rough model of the office TCL/Rheem unit, fitted to logged data.

What the logs show (Dec 2026, office held at 22.5 °C):

* The unit reads its own sensor ~4 °C warm in heat while running, ~2.5 °C
  once it has been off a while.
* It runs at two levels in practice: ~230 W near its setpoint, ~450 W when the
  setpoint is well above what it reads. Sent setpoint ~25 gives 230 W; 27+
  gives 450 W.
* After a long off it starts at the high level for the first ~25 minutes.
* 230 W is slightly short of the load near 0-5 °C outside (room falls about
  0.1 °C/h) and slightly over it near 10 °C; 450 W heats the room about
  0.4 °C/h.
* The room lags the unit by roughly 20 minutes.
"""

from __future__ import annotations

from custom_components.heatpump_pid.controller import HEAT, UnitState

LOW_W, HIGH_W = 230.0, 450.0
OFFSET_ON, OFFSET_OFF = 4.0, 2.5  # unit sensor reads this much warm (more while running)
OFFSET_TAU_S = 900.0
C_PER_WH = 0.0024  # room °C/h per watt of electrical surplus
LAG_S = 1200.0


class OfficeUnit:
    def __init__(self, room: float = 22.2, outdoor: float = 5.0, setpoint: float = 25.0) -> None:
        self.room = room
        self.outdoor = outdoor
        self.setpoint = setpoint
        self.mode = HEAT
        self.on = False
        self.power = 0.0
        self.heat = 0.0  # lagged power reaching the room
        self.run_s = 0.0
        self.off_s = 3600.0
        self.starts = 0
        self.energy_wh = 0.0
        self.offset = OFFSET_OFF
        self.cold = True

    @property
    def unit_temp(self) -> float:
        return self.room + self.offset

    def need_w(self) -> float:
        return 255.0 - 10.0 * (self.outdoor - 5.0)

    def step(self, dt: float) -> None:
        d = self.setpoint - self.unit_temp
        if self.on and d < -1.8:
            self.on = False
        elif not self.on and d >= 0.0:
            self.on = True
            self.starts += 1
            self.cold = self.off_s > 1800
            self.run_s = 0.0
        if self.on:
            self.run_s += dt
            self.off_s = 0.0
            if self.cold and self.run_s < 1500:
                self.power = HIGH_W
            else:
                self.power = HIGH_W if d > 1.5 else LOW_W
        else:
            self.off_s += dt
            self.power = 0.0
        b = dt / (OFFSET_TAU_S + dt)
        self.offset += b * ((OFFSET_ON if self.on else OFFSET_OFF) - self.offset)
        a = dt / (LAG_S + dt)
        self.heat += a * (self.power - self.heat)
        self.room += (self.heat - self.need_w()) * C_PER_WH * dt / 3600.0
        self.energy_wh += self.power * dt / 3600.0

    def state(self) -> UnitState:
        return UnitState(
            unit_temp=round(self.unit_temp),
            unit_setpoint=self.setpoint,
            hz=70.0 if self.on else 0.0,
            power=self.power,
            running=self.on,
        )


def simulate(ctrl, unit: OfficeUnit, target: float, hours: float, dt: float = 60.0):
    """Run the controller against the plant. Returns room temps and decisions."""
    temps, reasons = [], []
    for i in range(int(hours * 3600 / dt)):
        t = i * dt
        d = ctrl.update(t, HEAT, target, round(unit.room, 1), unit.state())
        unit.setpoint = d.setpoint
        unit.step(dt)
        temps.append(unit.room)
        reasons.append(d.reason)
    return temps, reasons
