"""Takeoff: full throttle, hold the runway heading, rotate, climb straight ahead."""
from navigation import clamp, wrap180
from xplane import PARK_BRAKE

ROTATE_KT = 55.0     # start raising the nose
ROTATE_PITCH = 7.0   # nose-up attitude to hold until the wheels leave the ground
CLIMB_KT = 75.0      # airspeed to hold in the climb (about best rate of climb)
END_FT = 500.0       # height above the ground at which the phase ends


class Takeoff:
    name = "takeoff"

    def start(self, f):
        self.t0 = f.t
        self.rotating = False
        self.airborne = False
        f.xp.set(PARK_BRAKE, 0)

    def step(self, f, dt):
        ap = f.ap
        ap.throttle(clamp((f.t - self.t0) / 3.0, 0.0, 1.0), dt, rate=1.0)

        if not self.rotating and f.ias >= ROTATE_KT:
            self.rotating = True
            f.note(f"rotate at {f.ias:.0f} kt")
        if not self.airborne and not f.on_ground and f.agl_ft > 10.0:
            self.airborne = True
            f.note(f"airborne at {f.ias:.0f} kt, {f.along:.0f} m down the runway")

        if f.on_ground:
            ap.steer(wrap180(f.rwy.heading - f.hdg), dt)
            ap.wings_level_on_ground()
            if self.rotating:
                ap.pitch(ROTATE_PITCH, dt, integrate=False, firm=True)
            else:
                ap.elevator(0.0, dt)
        else:
            ap.climb_at(CLIMB_KT, dt, lowest=6.0)
            # Stay over the runway centreline while climbing out.
            ap.follow(f.rwy.course(0.0), f.right, f.track, dt, limit=15.0)
            ap.yaw()

        return self.airborne and f.agl_ft >= END_FT
