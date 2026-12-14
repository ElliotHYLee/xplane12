"""Fly one full circuit in X-Plane 12: takeoff, climb, cruise, turn, approach, flare, rollout.

Start with the Cessna 172 lined up on a runway, engine running, sim not paused.

Usage:
    python main.py                  # right-hand circuit at 1000 ft
    python main.py --side left      # turn left instead
    python main.py --height 1200    # circuit height above the runway, ft
    python main.py --log flight.csv # also write a detailed log

Press Ctrl+C to stop; the controls are handed back at once.
"""
import argparse
import os
import sys
import time

import phases
from autopilot import Autopilot
from navigation import M2FT, Circuit, find_runway, wrap180
from xplane import FLAPS, OVERRIDE, PARK_BRAKE, THROTTLE, YOKE_PITCH, YOKE_ROLL, YOKE_YAW, XPlane

RATE_HZ = 20
TIME_LIMIT_S = 900
APT_DAT = os.path.join("Global Scenery", "Global Airports", "Earth nav data", "apt.dat")


class Flight:
    """Everything a phase needs: aircraft state, autopilot, runway and circuit."""

    def __init__(self, xp, ap, runway, circuit):
        self.xp, self.ap, self.rwy, self.circuit = xp, ap, runway, circuit
        self.field_elev_m = xp.state["elev"]    # the aircraft starts on the runway
        self.t0 = time.time()
        self.t = 0.0
        self.levelled = False       # set once circuit height has been reached
        self.path_to_go = 0.0       # flight-path distance to the aim point, m
        self.final_trim = 0.0
        self.vs = 0.0
        self.update()

    def update(self):
        s = self.xp.state
        self.t = time.time() - self.t0
        self.last_vs = self.vs
        self.ias, self.gs, self.vs = s["ias"], s["gs"], s["vs"]
        self.theta, self.phi = s["theta"], s["phi"]
        self.on_ground = s["onground"] > 0.5
        self.agl_ft = s["agl"] * M2FT
        self.height_ft = (s["elev"] - self.field_elev_m) * M2FT     # above the runway
        self.hdg = s["true_psi"]
        # Ground track, converted to true; when nearly stopped, use the heading.
        self.track = s["hpath"] + wrap180(s["true_psi"] - s["psi"]) if self.gs > 10.0 else self.hdg
        self.along, self.right = self.rwy.position(s["lat"], s["lon"])

    def note(self, text):
        print(f"{self.t:6.1f}s  ** {text}", flush=True)

    def status(self, phase):
        print(f"{self.t:6.1f}s  {phase:<8} ias {self.ias:5.1f}  height {self.height_ft:5.0f} ft  "
              f"vs {self.vs:5.0f}  pitch {self.theta:5.1f}  roll {self.phi:5.1f}  "
              f"along {self.along:6.0f}  right {self.right:6.0f}  "
              f"thr {self.ap.thr:4.2f}  rpm {self.xp.state['rpm']:4.0f}  "
              f"flap {self.xp.state['flaps']:4.2f}", flush=True)


def problem(f, phase):
    """Return a reason to abort, or None."""
    if abs(f.phi) > 60.0 or f.theta > 30.0 or f.theta < -25.0:
        return f"unusual attitude (pitch {f.theta:.0f}, roll {f.phi:.0f})"
    if phase in ("climb", "cruise") and f.agl_ft < 300.0:
        return f"only {f.agl_ft:.0f} ft above the ground"
    if f.t > TIME_LIMIT_S:
        return "time limit reached"
    return None


def fly(args):
    xp = XPlane(rate_hz=RATE_HZ)
    log = None
    try:
        if not xp.connect():
            print("No reply from X-Plane on UDP 49000. Is the sim running?")
            return 1
        s = xp.state
        if not s["onground"]:
            print("The aircraft is not on the ground. Start lined up on a runway.")
            return 1
        if not s["running"]:
            print("The engine is not running. Start it, then run this again.")
            return 1
        if s["paused"]:
            print("The sim is paused. Unpause it, then run this again.")
            return 1

        runway = find_runway(os.path.join(args.xplane, APT_DAT), s["lat"], s["lon"], s["true_psi"])
        if runway is None:
            print("The aircraft is not lined up on a runway. Line up, then run this again.")
            return 1
        side = +1 if args.side == "right" else -1
        circuit = Circuit(runway, side=side, pattern_ft=args.height)
        f = Flight(xp, Autopilot(xp), runway, circuit)
        print(f"Runway {runway.name}: {runway.length_m:.0f} m, heading {runway.heading:.0f} true, "
              f"landing threshold {runway.displaced_m:.0f} m in from the end.")
        print(f"Circuit: {args.side} turns, {args.height:.0f} ft above the runway, downwind "
              f"{circuit.width_m:.0f} m out, aim point {circuit.aim_along:.0f} m from the runway end.")
        if args.log:
            log = open(args.log, "w")
            log.write("t,phase,ias,gs,height_ft,agl_ft,vs,theta,phi,hdg,track,along,right,"
                      "thr,elev,pitch_cmd,roll_cmd,flaps,path_to_go,rpm,thr_actual\n")

        xp.set(OVERRIDE, 1)
        todo = [cls() for cls in phases.ALL]
        phase = todo.pop(0)
        phase.start(f)
        lowest_agl = f.agl_ft
        next_tick = next_print = time.time()
        last = time.time()
        tick = 0

        while True:
            xp.poll()
            now = time.time()
            if now < next_tick:
                continue
            next_tick = now + 1.0 / RATE_HZ
            dt = min(now - last, 0.2)
            last = now
            if xp.state["paused"]:
                continue
            f.update()
            tick += 1

            reason = problem(f, phase.name)
            if reason:
                print(f"{f.t:6.1f}s  ABORT in {phase.name}: {reason}. Controls released.")
                return 1

            lowest_agl = min(lowest_agl, f.agl_ft)
            done = phase.step(f, dt)

            if log and tick % 4 == 0:
                log.write(f"{f.t:.2f},{phase.name},{f.ias:.1f},{f.gs:.1f},{f.height_ft:.1f},"
                          f"{f.agl_ft:.1f},{f.vs:.0f},{f.theta:.2f},{f.phi:.2f},{f.hdg:.2f},"
                          f"{f.track:.2f},{f.along:.1f},{f.right:.1f},{f.ap.thr:.3f},"
                          f"{f.ap.elev:.3f},{f.ap.pitch_cmd:.2f},{f.ap.roll_cmd:.2f},"
                          f"{xp.state['flaps']:.2f},{f.path_to_go:.0f},{xp.state['rpm']:.0f},"
                          f"{xp.state['throttle']:.2f}\n")
            if now >= next_print:
                next_print = now + (0.5 if phase.name in ("flare", "rollout") else 2.0)
                f.status(phase.name)
                xp.set(OVERRIDE, 1)     # re-assert, in case something else switched it off

            if done:
                if phase.name in ("climb", "cruise", "turn"):
                    f.note(f"{phase.name} finished; lowest height above ground {lowest_agl:.0f} ft")
                if not todo:
                    break
                phase = todo.pop(0)
                phase.start(f)
                lowest_agl = f.agl_ft
                f.note(f"phase: {phase.name}")

        # Stopped on the runway: secure the aircraft.
        xp.set(THROTTLE, 0)
        xp.set(PARK_BRAKE, 1)
        xp.set(FLAPS, 0)
        for control in (YOKE_PITCH, YOKE_ROLL, YOKE_YAW):
            xp.set(control, 0)
        f.note(f"stopped {f.along - runway.displaced_m:.0f} m past the threshold, "
               f"{abs(f.right):.1f} m {'right' if f.right > 0 else 'left'} of centreline. "
               f"Parking brake set. Flight complete.")
        return 0
    except KeyboardInterrupt:
        print("Stopped by Ctrl+C. Controls released.")
        return 1
    finally:
        if log:
            log.close()
        xp.close()


def main():
    parser = argparse.ArgumentParser(description="Fly one circuit in X-Plane 12.")
    parser.add_argument("--side", choices=["left", "right"], default="right",
                        help="direction of the circuit turns (default: right)")
    parser.add_argument("--height", type=float, default=1000.0,
                        help="circuit height above the runway in ft (default: 1000)")
    parser.add_argument("--xplane", default=r"C:\X-Plane 12", help="X-Plane install folder")
    parser.add_argument("--log", help="write a detailed CSV log to this file")
    return fly(parser.parse_args())


if __name__ == "__main__":
    sys.exit(main())
