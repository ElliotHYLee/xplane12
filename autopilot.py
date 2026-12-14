"""Basic control rules, shared by every phase.

Inner rules move the controls to hold an attitude:
    pitch()  elevator  -> pitch angle
    bank()   ailerons  -> bank angle
    yaw()    rudder    -> balanced flight in the air
    steer()  rudder    -> heading on the runway
Outer rules decide which attitude or power to ask for:
    climb_at()        pitch for an airspeed at fixed power
    vertical_speed()  pitch for a climb or descent rate
    altitude()        climb/descent rate for a height
    airspeed()        throttle for an airspeed
    track(), follow() bank for a ground track, or to follow a line over the ground
"""
import math

from navigation import clamp, wrap180
from xplane import THROTTLE, YOKE_PITCH, YOKE_ROLL, YOKE_YAW

# Heading hold on the runway. Raise STEER_KP for a firmer hold; lower it, or
# raise STEER_KD, if the nose starts to swing left and right.
STEER_KP = 0.15      # rudder per degree of heading error
STEER_KI = 0.10      # rudder per degree-second of accumulated error
STEER_KD = 0.05      # rudder per degree/second of yaw rate
STEER_INT_MAX = 6.0  # limit on the accumulated error, deg*s


class Autopilot:
    def __init__(self, xp):
        self.xp = xp
        self.s = xp.state
        self.thr = self.s["throttle"]       # last throttle commanded
        self.elev = 0.0                     # last elevator commanded
        self.pitch_cmd = self.s["theta"]    # pitch target after rate limiting
        self.roll_cmd = self.s["phi"]       # bank target after rate limiting
        self.elev_int = 0.0
        self.roll_int = 0.0
        self.vs_int = None                  # pitch (deg) held by the vertical-speed rule
        self.spd_int = 0.0
        self.spd_cmd = None                 # airspeed target after rate limiting
        self.steer_int = 0.0
        self.rudder_bias = 0.0              # steady rudder needed at full power

    # ---- throttle ------------------------------------------------------------
    def throttle(self, target, dt, rate=0.5):
        """Move the throttle toward target, at most `rate` per second."""
        self.thr += clamp(clamp(target, 0.0, 1.0) - self.thr, -rate * dt, rate * dt)
        self.xp.set(THROTTLE, self.thr)

    def airspeed(self, ias_target, base_throttle, dt):
        """Throttle for an airspeed. base_throttle is the rough setting expected.

        A new target is approached at 1.5 kt/s, so the throttle does not slam
        shut or open when the target changes between phases.
        """
        if self.spd_cmd is None:
            self.spd_cmd = self.s["ias"]
        self.spd_cmd += clamp(ias_target - self.spd_cmd, -1.5 * dt, 1.5 * dt)
        err = self.spd_cmd - self.s["ias"]
        raw = base_throttle + 0.06 * err + self.spd_int
        saturated = (raw >= 1.0 and err > 0) or (raw <= 0.0 and err < 0)
        if not saturated:
            self.spd_int = clamp(self.spd_int + 0.005 * err * dt, -0.35, 0.35)
        self.throttle(raw, dt, rate=0.25)

    # ---- pitch ---------------------------------------------------------------
    def elevator(self, target, dt, rate=0.3):
        """Move the elevator directly toward a position (used on the ground)."""
        self.elev += clamp(target - self.elev, -rate * dt, rate * dt)
        self.xp.set(YOKE_PITCH, self.elev)
        self.pitch_cmd = self.s["theta"]
        self.elev_int = 0.0

    def pitch(self, target, dt, rate=3.0, integrate=True, firm=False):
        """Elevator for a pitch angle. The target moves at most `rate` deg/s.

        firm=True uses stronger settings, for the flare, where the elevator
        needed changes quickly as the aircraft slows.
        """
        kp, ki = (0.14, 0.12) if firm else (0.08, 0.03)
        self.pitch_cmd += clamp(target - self.pitch_cmd, -rate * dt, rate * dt)
        err = self.pitch_cmd - self.s["theta"]
        if integrate:
            self.elev_int = clamp(self.elev_int + ki * err * dt, -0.4, 0.6)
        self.elev = clamp(kp * err - 0.03 * self.s["Q"] + self.elev_int, -0.5, 1.0)
        self.xp.set(YOKE_PITCH, self.elev)

    def climb_at(self, ias_target, dt, integrate=True, lowest=3.0):
        """Pitch for airspeed: lower the nose if slow, raise it if fast."""
        self.vs_int = None
        wanted = clamp(9.0 + 0.4 * (self.s["ias"] - ias_target), lowest, 12.0)
        self.pitch(wanted, dt, integrate=integrate)

    def vertical_speed(self, vs_target, dt, kp=0.007, ki=0.003, lo=-8.0, hi=12.0,
                       rate=3.0, stall_guard=True, firm=False):
        """Pitch for a climb or descent rate in ft/min."""
        if self.vs_int is None:
            self.vs_int = self.s["theta"]
        err = vs_target - self.s["vs"]
        self.vs_int = clamp(self.vs_int + ki * err * dt, lo, hi)
        target = clamp(self.vs_int + kp * err, lo, hi)
        if stall_guard and self.s["ias"] < 56.0:
            target = min(target, 0.0)       # too slow: put the nose down
        self.pitch(target, dt, rate=rate, firm=firm)

    def altitude(self, error_ft, dt, base_vs=0.0, gain=5.0, limit=400.0):
        """Hold a height. error_ft = wanted height minus actual height."""
        vs_target = base_vs + clamp(gain * error_ft, -limit, limit)
        self.vertical_speed(clamp(vs_target, -900.0, 700.0), dt)

    # ---- roll ----------------------------------------------------------------
    def wings_level_on_ground(self):
        self.roll_cmd = self.s["phi"]
        self.roll_int = 0.0
        self.xp.set(YOKE_ROLL, clamp(-0.03 * self.s["phi"] - 0.01 * self.s["P"], -0.3, 0.3))

    def bank(self, target, dt, limit=22.0, rate=8.0):
        """Ailerons for a bank angle (positive = right wing down)."""
        target = clamp(target, -limit, limit)
        self.roll_cmd += clamp(target - self.roll_cmd, -rate * dt, rate * dt)
        err = self.roll_cmd - self.s["phi"]
        self.roll_int = clamp(self.roll_int + 0.01 * err * dt, -0.15, 0.15)
        aileron = clamp(0.03 * err - 0.01 * self.s["P"] + self.roll_int, -0.6, 0.6)
        self.xp.set(YOKE_ROLL, aileron)

    def track(self, course, actual_track, dt, limit=22.0):
        """Bank toward a true ground track."""
        self.bank(1.2 * wrap180(course - actual_track), dt, limit=limit)

    def follow(self, course, offset_right_m, actual_track, dt, limit=22.0, trim=0.0, gain=0.12):
        """Follow a line over the ground. offset_right_m = metres right of the line.

        Far from the line this turns up to 40 degrees toward it; close in, the
        intercept angle shrinks in proportion to the remaining offset
        (`gain` degrees per metre).
        """
        intercept = clamp(gain * offset_right_m, -40.0, 40.0)
        self.track(course - intercept - trim, actual_track, dt, limit=limit)

    # ---- yaw -----------------------------------------------------------------
    def steer(self, heading_error, dt):
        """Rudder and nosewheel to hold a heading on the runway."""
        ias = self.s["ias"]
        self.steer_int = clamp(self.steer_int + heading_error * dt, -STEER_INT_MAX, STEER_INT_MAX)
        gain = clamp(1.0 - ias / 110.0, 0.4, 1.0)   # the rudder strengthens with speed
        rudder = gain * (STEER_KP * heading_error + STEER_KI * self.steer_int
                         - STEER_KD * self.s["R"])
        self.xp.set(YOKE_YAW, clamp(rudder, -1.0, 1.0))
        # Remember the steady part, to keep holding it once airborne.
        self.rudder_bias = clamp(STEER_KI * self.steer_int, -0.5, 0.5) * gain

    def yaw(self):
        """Rudder in the air: cancel the propeller's pull and damp any swing."""
        speed = max(self.s["gs"], 20.0)
        turn_yaw = math.degrees(9.81 * math.sin(math.radians(self.s["phi"])) / speed)
        rudder = self.rudder_bias * self.thr - 0.02 * (self.s["R"] - turn_yaw)
        self.xp.set(YOKE_YAW, clamp(rudder, -0.5, 0.5))
