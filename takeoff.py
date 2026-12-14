"""Automatic takeoff for the Cessna 172 in X-Plane 12, over UDP port 49000.

Start with the aircraft lined up on the runway, engine running.

Usage:
    python takeoff.py              # take off and climb to 500 ft above ground
    python takeoff.py --agl 1000   # climb to 1000 ft above ground instead
    python takeoff.py --reset      # put the aircraft back where the flight started

How it works: RREF requests stream the flight state back to us, DREF packets
write the controls. sim/operation/override/override_joystick lets the script
own the yoke and rudder; it is switched off again when the script ends.
"""
import socket
import struct
import sys
import time

XPLANE = ("127.0.0.1", 49000)
RATE_HZ = 20

ROTATE_KT = 55.0        # start raising the nose
CLIMB_KT = 75.0         # airspeed to hold in the climb (about Vy)
CLIMB_PITCH_DEG = 9.0   # nominal climb pitch attitude
GROUND_TIMEOUT_S = 90   # give up if not airborne by then

# Heading hold on the runway (rudder and nosewheel). Raise HDG_KP for a firmer
# hold; lower it, or raise HDG_KD, if the nose starts to swing left and right.
HDG_KP = 0.15           # rudder per degree of heading error
HDG_KI = 0.10           # rudder per degree-second of accumulated error
HDG_KD = 0.05           # rudder per degree/second of yaw rate
HDG_INT_MAX = 6.0       # limit on the accumulated error, deg*s

STATE = {
    "psi":      "sim/flightmodel/position/psi",        # true heading, deg
    "theta":    "sim/flightmodel/position/theta",      # pitch, deg
    "phi":      "sim/flightmodel/position/phi",        # roll, deg
    "P":        "sim/flightmodel/position/P",          # roll rate, deg/s
    "Q":        "sim/flightmodel/position/Q",          # pitch rate, deg/s
    "R":        "sim/flightmodel/position/R",          # yaw rate, deg/s
    "ias":      "sim/cockpit2/gauges/indicators/airspeed_kts_pilot",
    "agl":      "sim/flightmodel/position/y_agl",      # metres
    "onground": "sim/flightmodel/failures/onground_any",
    "rpm":      "sim/cockpit2/engine/indicators/engine_speed_rpm[0]",
    "running":  "sim/flightmodel/engine/ENGN_running[0]",
    "paused":   "sim/time/paused",
}
KEYS = list(STATE)

OVERRIDE = "sim/operation/override/override_joystick"
YOKE_PITCH = "sim/joystick/yoke_pitch_ratio"      # +1 = full pull (nose up)
YOKE_ROLL = "sim/joystick/yoke_roll_ratio"        # +1 = full right
YOKE_YAW = "sim/joystick/yoke_heading_ratio"      # +1 = full right rudder
THROTTLE = "sim/cockpit2/engine/actuators/throttle_ratio_all"
PARK_BRAKE = "sim/cockpit2/controls/parking_brake_ratio"

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.settimeout(0.2)
state = {}


def set_dref(name, value):
    sock.sendto(struct.pack("<4sxf500s", b"DREF", float(value), name.encode()), XPLANE)


def command(name):
    sock.sendto(b"CMND\x00" + name.encode(), XPLANE)


def subscribe(freq_hz):
    for index, key in enumerate(KEYS):
        sock.sendto(struct.pack("<4sxii400s", b"RREF", freq_hz, index, STATE[key].encode()), XPLANE)


def poll():
    """Read one datagram of state, if any."""
    try:
        data, _ = sock.recvfrom(65536)
    except socket.timeout:
        return
    if data[:4] != b"RREF":
        return
    for offset in range(5, len(data) - 7, 8):
        index, value = struct.unpack_from("<if", data, offset)
        if 0 <= index < len(KEYS):
            state[KEYS[index]] = value


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def takeoff(target_agl_ft):
    subscribe(RATE_HZ)
    deadline = time.time() + 4
    while len(state) < len(KEYS) and time.time() < deadline:
        poll()
    if len(state) < len(KEYS):
        print("No reply from X-Plane on UDP 49000. Is the sim running?")
        return 1
    if not state["onground"]:
        print("The aircraft is not on the ground. Reset first: python takeoff.py --reset")
        return 1
    if not state["running"]:
        print("The engine is not running. Start it, then run this again.")
        return 1
    if state["paused"]:
        print("The sim is paused. Unpause it, then run this again.")
        return 1

    runway_hdg = state["psi"]
    print(f"Holding runway heading {runway_hdg:.0f} deg true. Releasing brake, full throttle.")
    set_dref(OVERRIDE, 1)
    set_dref(PARK_BRAKE, 0)

    start = time.time()
    next_tick = start
    next_print = start
    airborne_at = None
    phase = "roll"
    pitch_target = 0.0
    hdg_int = 0.0          # accumulated heading error on the ground, deg*s
    air_int = 0.0          # accumulated heading error in the air, deg*s
    liftoff_rudder = 0.0

    while True:
        poll()
        now = time.time()
        if now < next_tick:
            continue
        next_tick = now + 1.0 / RATE_HZ
        t = now - start

        ias = state["ias"]
        agl_ft = state["agl"] * 3.28084
        hdg_err = wrap180(runway_hdg - state["psi"])
        on_ground = state["onground"] > 0.5

        # Heading hold. Three terms, each fixing a different problem:
        #   proportional (HDG_KP): rudder in proportion to the heading error
        #   integral     (HDG_KI): keeps adding rudder while an error remains, so the
        #                          steady left pull from the propeller is cancelled
        #   damping      (HDG_KD): opposes the yaw rate, so the nose does not swing
        # The rudder gets stronger with airspeed, so the gains shrink as speed builds.
        if on_ground:
            hdg_int = clamp(hdg_int + hdg_err / RATE_HZ, -HDG_INT_MAX, HDG_INT_MAX)
            # Remember the steady rudder in use, to keep holding it after liftoff.
            liftoff_rudder = clamp(HDG_KI * hdg_int, -0.5, 0.5) * clamp(1.0 - ias / 110.0, 0.4, 1.0)
        gain = clamp(1.0 - ias / 110.0, 0.4, 1.0)
        ground_rudder = clamp(
            gain * (HDG_KP * hdg_err + HDG_KI * hdg_int - HDG_KD * state["R"]), -1.0, 1.0)

        if phase == "roll" and ias >= ROTATE_KT:
            phase = "rotate"
            print(f"{t:5.1f}s  rotate at {ias:.0f} kt")
        if phase == "rotate" and not on_ground and agl_ft > 10:
            phase = "climb"
            airborne_at = t
            print(f"{t:5.1f}s  airborne")

        # Throttle: ramp to full over 3 seconds, then keep it there.
        set_dref(THROTTLE, clamp(t / 3.0, 0.0, 1.0))

        if phase == "roll":
            # Steer down the runway with rudder and nosewheel; keep wings level.
            rudder = ground_rudder
            aileron = clamp(-0.02 * state["phi"], -0.3, 0.3)
            elevator = 0.0
        else:
            # Pitch for airspeed: lower the nose if slow, raise it if fast.
            wanted = clamp(CLIMB_PITCH_DEG + 0.4 * (ias - CLIMB_KT), 3.0, 12.0)
            step = 3.0 / RATE_HZ                     # move the target 3 deg/s at most
            pitch_target += clamp(wanted - pitch_target, -step, step)
            elevator = clamp(0.08 * (pitch_target - state["theta"]) - 0.03 * state["Q"], -0.4, 0.8)
            if on_ground:
                rudder = ground_rudder
                aileron = clamp(-0.03 * state["phi"] - 0.01 * state["P"], -0.5, 0.5)
            else:
                # In the air, heading is corrected by banking, not by rudder.
                # The integral removes the small error a plain bank rule leaves.
                air_int = clamp(air_int + hdg_err / RATE_HZ, -20.0, 20.0)
                roll_target = clamp(2.0 * hdg_err + 0.3 * air_int, -15.0, 15.0)
                aileron = clamp(0.03 * (roll_target - state["phi"]) - 0.01 * state["P"], -0.6, 0.6)
                # Hold the rudder that was working at liftoff; damp any yaw swing.
                rudder = clamp(liftoff_rudder - 0.02 * state["R"], -0.5, 0.5)

        set_dref(YOKE_PITCH, elevator)
        set_dref(YOKE_ROLL, aileron)
        set_dref(YOKE_YAW, rudder)

        if now >= next_print:
            next_print = now + 1.0
            print(f"{t:5.1f}s  {phase:<6} ias {ias:5.1f} kt  agl {agl_ft:6.0f} ft  "
                  f"pitch {state['theta']:5.1f}  roll {state['phi']:5.1f}  "
                  f"hdg err {hdg_err:5.1f}  rpm {state['rpm']:4.0f}")

        if phase == "climb" and agl_ft >= target_agl_ft:
            print(f"{t:5.1f}s  reached {agl_ft:.0f} ft above ground, "
                  f"{t - airborne_at:.0f} s after liftoff. Takeoff complete.")
            return 0
        if phase != "climb" and t > GROUND_TIMEOUT_S:
            print("Not airborne in time. Aborting: throttle idle, parking brake set.")
            set_dref(THROTTLE, 0)
            set_dref(PARK_BRAKE, 1)
            return 1
        if phase == "climb" and on_ground and t - airborne_at > 2:
            print("Touched the ground again after liftoff. Aborting: throttle idle.")
            set_dref(THROTTLE, 0)
            return 1


def main():
    try:
        if "--reset" in sys.argv:
            command("sim/operation/reset_flight")
            print("Sent reset: X-Plane is reloading the flight at its starting position.")
            return 0
        agl = 500.0
        if "--agl" in sys.argv:
            agl = float(sys.argv[sys.argv.index("--agl") + 1])
        return takeoff(agl)
    except KeyboardInterrupt:
        print("Stopped by Ctrl+C.")
        return 1
    finally:
        # Hand the controls back and stop the data stream.
        set_dref(OVERRIDE, 0)
        subscribe(0)
        sock.close()


if __name__ == "__main__":
    sys.exit(main())
