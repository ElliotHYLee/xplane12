"""Demo: read live values from X-Plane 12 over UDP (RREF protocol).

X-Plane listens on UDP 49000. For each dataref we send an RREF request,
and X-Plane streams the values back to the socket that asked.

Usage:
    python reader.py            # one snapshot
    python reader.py --watch    # refresh once per second until Ctrl+C
"""
import socket
import struct
import sys
import time

XPLANE = ("127.0.0.1", 49000)

# (label, dataref, scale, unit)
DATAREFS = [
    ("Latitude",       "sim/flightmodel/position/latitude",                          1.0,      "deg"),
    ("Longitude",      "sim/flightmodel/position/longitude",                         1.0,      "deg"),
    ("Altitude",       "sim/cockpit2/gauges/indicators/altitude_ft_pilot",           1.0,      "ft"),
    ("Height AGL",     "sim/flightmodel/position/y_agl",                             3.28084,  "ft"),
    ("Airspeed",       "sim/cockpit2/gauges/indicators/airspeed_kts_pilot",          1.0,      "kt"),
    ("Groundspeed",    "sim/flightmodel/position/groundspeed",                       1.94384,  "kt"),
    ("Vertical speed", "sim/cockpit2/gauges/indicators/vvi_fpm_pilot",               1.0,      "fpm"),
    ("Heading (mag)",  "sim/cockpit2/gauges/indicators/heading_electric_deg_mag_pilot", 1.0,   "deg"),
    ("Pitch",          "sim/flightmodel/position/theta",                             1.0,      "deg"),
    ("Roll",           "sim/flightmodel/position/phi",                               1.0,      "deg"),
    ("Engine RPM",     "sim/cockpit2/engine/indicators/engine_speed_rpm[0]",         1.0,      "rpm"),
    ("Throttle",       "sim/cockpit2/engine/actuators/throttle_ratio[0]",            100.0,    "%"),
    ("Mixture",        "sim/cockpit2/engine/actuators/mixture_ratio[0]",             100.0,    "%"),
    ("Fuel left",      "sim/cockpit2/fuel/fuel_quantity[0]",                         1.0,      "kg"),
    ("Fuel right",     "sim/cockpit2/fuel/fuel_quantity[1]",                         1.0,      "kg"),
    ("Flaps",          "sim/cockpit2/controls/flap_handle_deploy_ratio",             100.0,    "%"),
    ("Parking brake",  "sim/cockpit2/controls/parking_brake_ratio",                  100.0,    "%"),
    ("On ground",      "sim/flightmodel/failures/onground_any",                      1.0,      ""),
    ("Paused",         "sim/time/paused",                                            1.0,      ""),
]

# Text datarefs arrive one character per index.
NAME_REF = "sim/aircraft/view/acf_descrip"
NAME_LEN = 40
ALL_REFS = [d[1] for d in DATAREFS] + [f"{NAME_REF}[{i}]" for i in range(NAME_LEN)]


def subscribe(sock, freq_hz):
    """Ask X-Plane to send every dataref freq_hz times per second (0 = stop)."""
    for index, ref in enumerate(ALL_REFS):
        sock.sendto(struct.pack("<4sxii400s", b"RREF", freq_hz, index, ref.encode()), XPLANE)


def receive(sock, values, seconds):
    """Collect replies into values {index: float} for up to `seconds`."""
    deadline = time.time() + seconds
    while time.time() < deadline:
        try:
            data, _ = sock.recvfrom(65536)
        except socket.timeout:
            continue
        if data[:4] != b"RREF":
            continue
        for offset in range(5, len(data) - 7, 8):
            index, value = struct.unpack_from("<if", data, offset)
            values[index] = value
        if seconds > 1 and len(values) == len(ALL_REFS):
            break


def show(values):
    n = len(DATAREFS)
    name = "".join(
        chr(int(values[n + i])) for i in range(NAME_LEN)
        if n + i in values and 32 <= int(values[n + i]) < 127
    )
    print(f"Aircraft: {name or '(unknown)'}")
    for i, (label, _, scale, unit) in enumerate(DATAREFS):
        if i in values:
            print(f"  {label:<15} {values[i] * scale:>12.3f} {unit}")
        else:
            print(f"  {label:<15} {'no data':>12}")


def main():
    watch = "--watch" in sys.argv
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.5)
    values = {}
    try:
        subscribe(sock, 5)
        receive(sock, values, 4)
        if not values:
            print("No reply from X-Plane on UDP 49000. Is the sim running?")
            return 1
        show(values)
        while watch:
            receive(sock, values, 1)
            print()
            show(values)
    except KeyboardInterrupt:
        pass
    finally:
        subscribe(sock, 0)  # stop the stream
        sock.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
