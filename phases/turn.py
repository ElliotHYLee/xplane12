"""Turn: start the descent, turn onto the base leg, and fly it toward the runway line."""
from xplane import FLAPS
from .approach import descend_on_slope

DOWNWIND_KT = 80.0
BASE_KT = 70.0
DESCENT_THROTTLE = 0.35   # rough throttle for the descent
BASE_LEAD_M = 450.0       # start the turn onto base this far before the base line
FINAL_LEAD_M = 400.0      # hand over to the approach this far from the runway line


class Turn:
    name = "turn"

    def start(self, f):
        self.on_base = False
        f.path_to_go = f.circuit.descent_path_m     # flight-path distance to the aim point
        f.xp.set(FLAPS, 1.0 / 3.0)
        f.note("descent begins, flaps 10")

    def step(self, f, dt):
        c = f.circuit
        f.path_to_go -= f.gs * dt

        if not self.on_base and f.along <= c.base_along + BASE_LEAD_M:
            self.on_base = True
            f.xp.set(FLAPS, 2.0 / 3.0)
            f.note("turning base, flaps 20")

        if self.on_base:
            f.ap.follow(f.rwy.course(-90.0 * c.side), c.base_offset(f.along, f.right), f.track, dt)
            f.ap.airspeed(BASE_KT, DESCENT_THROTTLE, dt)
        else:
            f.ap.follow(f.rwy.course(180.0), c.downwind_offset(f.along, f.right), f.track, dt)
            f.ap.airspeed(DOWNWIND_KT, DESCENT_THROTTLE, dt)

        descend_on_slope(f, dt)
        f.ap.yaw()
        return self.on_base and c.side * f.right <= FINAL_LEAD_M
