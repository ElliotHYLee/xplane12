"""Approach: line up with the runway and descend on a 3-degree slope to the aim point."""
from navigation import M2FT, clamp
from xplane import FLAPS

FINAL_KT = 65.0
FINAL_THROTTLE = 0.35
FLARE_FT = 20.0           # height above the runway at which the flare begins


def descend_on_slope(f, dt):
    """Hold the height that the 3-degree slope gives for the distance still to fly."""
    c = f.circuit
    slope_ft = max(f.path_to_go, 0.0) * c.tan_slope * M2FT
    if slope_ft >= c.pattern_ft:
        f.ap.altitude(c.pattern_ft - f.height_ft, dt)            # not at the slope yet
    else:
        sink = -f.gs * M2FT * 60.0 * c.tan_slope                 # ft/min along the slope
        sink *= min(1.0, (c.pattern_ft - slope_ft) / 40.0)       # ease into the descent
        f.ap.altitude(slope_ft - f.height_ft, dt, base_vs=sink, limit=300.0)


class Approach:
    name = "approach"

    def start(self, f):
        self.offset_int = 0.0
        self.full_flaps = False
        f.note("turning final")

    def step(self, f, dt):
        f.path_to_go = f.circuit.aim_along - f.along
        # Full flaps once the turn is nearly finished, not in the middle of it.
        if not self.full_flaps and abs(f.right) < 60.0:
            self.full_flaps = True
            f.xp.set(FLAPS, 1.0)
            f.note("lined up, flaps 30")
        # Slowly trim out any steady offset from the centreline once close to it.
        if abs(f.right) < 30.0:
            self.offset_int = clamp(self.offset_int + 0.008 * f.right * dt, -3.0, 3.0)
        limit = 20.0 if f.height_ft > 300.0 else 10.0
        f.ap.follow(f.rwy.course(0.0), f.right, f.track, dt, limit=limit, trim=self.offset_int,
                    gain=0.2)
        f.ap.airspeed(FINAL_KT if self.full_flaps else 70.0, FINAL_THROTTLE, dt)
        descend_on_slope(f, dt)
        f.ap.yaw()
        f.final_trim = self.offset_int
        return f.agl_ft < FLARE_FT
