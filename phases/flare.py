"""Flare: close the throttle and raise the nose so the descent slows to a gentle touchdown."""

from navigation import clamp

MIN_PITCH = 3.0      # nose-up attitude to reach before touchdown, so the main wheels land first
MAX_PITCH = 10.0


class Flare:
    name = "flare"

    def start(self, f):
        self.t0 = f.t
        self.pitch0 = f.theta
        self.agl0 = max(f.agl_ft, 5.0)
        f.note(f"flare at {f.agl_ft:.0f} ft, {f.ias:.0f} kt, sinking {-f.vs:.0f} ft/min")

    def step(self, f, dt):
        ap = f.ap
        ap.throttle(0.0, dt, rate=0.15)     # ease the power off, so speed is not lost early
        # The lower the aircraft, the slower it is allowed to sink.
        agl = max(f.agl_ft, 0.0)
        sink_target = -(50.0 + 16.0 * agl)
        # Lowest pitch allowed: no limit at the start of the flare, rising to
        # MIN_PITCH just above the runway. Raising the nose earlier than the
        # sink rate requires makes the aircraft float, slow down and drop.
        blend = clamp((self.agl0 - agl) / (self.agl0 - 2.0), 0.0, 1.0)
        floor = self.pitch0 + (MIN_PITCH - self.pitch0) * blend
        floor = min(floor, MIN_PITCH)
        ap.vertical_speed(sink_target, dt, kp=0.015, ki=0.006, lo=floor, hi=MAX_PITCH,
                          rate=5.0, stall_guard=False, firm=True)
        ap.follow(f.rwy.course(0.0), f.right, f.track, dt, limit=5.0, trim=f.final_trim, gain=0.2)
        ap.yaw()
        if f.on_ground:
            f.note(f"touchdown at {f.ias:.0f} kt, sinking {-f.last_vs:.0f} ft/min, "
                   f"{f.along - f.rwy.displaced_m:.0f} m past the threshold, "
                   f"{abs(f.right):.1f} m {'right' if f.right > 0 else 'left'} of centreline")
        return f.on_ground
