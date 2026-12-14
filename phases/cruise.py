"""Cruise: level on the downwind leg, parallel to the runway, flying back past it."""
from .climb import climb_then_hold


class Cruise:
    name = "cruise"

    def start(self, f):
        pass

    def step(self, f, dt):
        c = f.circuit
        f.ap.follow(f.rwy.course(180.0), c.downwind_offset(f.along, f.right), f.track, dt)
        climb_then_hold(f, dt)      # finishes the climb first if still below circuit height
        f.ap.yaw()
        # Ends where the 3-degree descent path to the runway begins.
        return f.along <= c.descent_along
