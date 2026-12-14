"""Climb: turn 90 degrees onto the crosswind leg and continue up to circuit height."""

CLIMB_KT = 75.0
CRUISE_KT = 90.0
CRUISE_THROTTLE = 0.60   # rough throttle for level flight at CRUISE_KT
LEVEL_OFF_FT = 100.0     # start levelling this far below circuit height
TURN_LEAD_M = 500.0      # start the turn onto downwind this far before the line


def climb_then_hold(f, dt):
    """Full-power climb until near circuit height, then hold height and speed."""
    ap = f.ap
    if not f.levelled and f.height_ft >= f.circuit.pattern_ft - LEVEL_OFF_FT:
        f.levelled = True
        f.note(f"levelling off at {f.height_ft:.0f} ft")
    if f.levelled:
        ap.altitude(f.circuit.pattern_ft - f.height_ft, dt)
        ap.airspeed(CRUISE_KT, CRUISE_THROTTLE, dt)
    else:
        ap.throttle(1.0, dt)
        ap.climb_at(CLIMB_KT, dt)


class Climb:
    name = "climb"

    def start(self, f):
        pass

    def step(self, f, dt):
        c = f.circuit
        f.ap.track(f.rwy.course(90.0 * c.side), f.track, dt, limit=20.0)
        climb_then_hold(f, dt)
        f.ap.yaw()
        return c.side * f.right >= c.width_m - TURN_LEAD_M
