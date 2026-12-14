"""Rollout: keep straight on the runway, brake to a stop."""
from navigation import clamp, wrap180
from xplane import PARK_BRAKE

BRAKE_BELOW_KT = 50.0
BRAKE_RATIO = 0.35


class Rollout:
    name = "rollout"

    def start(self, f):
        f.ap.steer_int = 0.0

    def step(self, f, dt):
        ap = f.ap
        ap.throttle(0.0, dt, rate=1.0)
        if f.on_ground:
            # Steer for the runway heading, angled slightly back toward the centreline.
            toward_centre = clamp(-0.3 * f.right, -5.0, 5.0)
            ap.steer(wrap180(f.rwy.heading + toward_centre - f.hdg), dt)
            ap.wings_level_on_ground()
            ap.elevator(0.0, dt)                    # let the nose come down gently
            if f.ias < BRAKE_BELOW_KT:
                f.xp.set(PARK_BRAKE, BRAKE_RATIO)
        else:
            # Bounced: hold a landing attitude with wings level until it settles.
            ap.pitch(4.0, dt)
            ap.bank(0.0, dt, limit=5.0)
            ap.yaw()
        return f.on_ground and f.gs < 0.5
