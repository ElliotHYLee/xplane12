"""UDP link to X-Plane 12 (port 49000): read values with RREF, write with DREF."""
import socket
import struct
import time

# Controls we write.
OVERRIDE = "sim/operation/override/override_joystick"   # 1 = script owns yoke and rudder
YOKE_PITCH = "sim/joystick/yoke_pitch_ratio"            # +1 = full pull (nose up)
YOKE_ROLL = "sim/joystick/yoke_roll_ratio"              # +1 = full right
YOKE_YAW = "sim/joystick/yoke_heading_ratio"            # +1 = full right rudder
THROTTLE = "sim/cockpit2/engine/actuators/throttle_ratio_all"
PARK_BRAKE = "sim/cockpit2/controls/parking_brake_ratio"
FLAPS = "sim/cockpit2/controls/flap_handle_request_ratio"   # 0, 1/3, 2/3, 1 on the C172

# Values we read, by short name.
STATE = {
    "lat":      "sim/flightmodel/position/latitude",
    "lon":      "sim/flightmodel/position/longitude",
    "elev":     "sim/flightmodel/position/elevation",       # metres above sea level
    "agl":      "sim/flightmodel/position/y_agl",           # metres above the ground
    "psi":      "sim/flightmodel/position/psi",             # heading, sim frame, deg
    "true_psi": "sim/flightmodel/position/true_psi",        # true heading, deg
    "hpath":    "sim/flightmodel/position/hpath",           # ground track, sim frame, deg
    "theta":    "sim/flightmodel/position/theta",           # pitch, deg
    "phi":      "sim/flightmodel/position/phi",             # roll, deg
    "P":        "sim/flightmodel/position/P",               # roll rate, deg/s
    "Q":        "sim/flightmodel/position/Q",               # pitch rate, deg/s
    "R":        "sim/flightmodel/position/R",               # yaw rate, deg/s
    "ias":      "sim/cockpit2/gauges/indicators/airspeed_kts_pilot",
    "gs":       "sim/flightmodel/position/groundspeed",     # m/s
    "vs":       "sim/flightmodel/position/vh_ind_fpm",      # vertical speed, ft/min
    "onground": "sim/flightmodel/failures/onground_any",
    "rpm":      "sim/cockpit2/engine/indicators/engine_speed_rpm[0]",
    "running":  "sim/flightmodel/engine/ENGN_running[0]",
    "throttle": "sim/cockpit2/engine/actuators/throttle_ratio_all",
    "flaps":    "sim/cockpit2/controls/flap_handle_deploy_ratio",
    "paused":   "sim/time/paused",
}


class XPlane:
    def __init__(self, datarefs=STATE, rate_hz=20, address=("127.0.0.1", 49000)):
        self.refs = datarefs
        self.keys = list(datarefs)
        self.rate_hz = rate_hz
        self.address = address
        self.state = {}
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def _subscribe(self, freq_hz):
        for index, key in enumerate(self.keys):
            packet = struct.pack("<4sxii400s", b"RREF", freq_hz, index, self.refs[key].encode())
            self.sock.sendto(packet, self.address)

    def connect(self, timeout=4.0):
        """Start the data stream. Returns True once every value has arrived."""
        self._subscribe(self.rate_hz)
        deadline = time.time() + timeout
        while len(self.state) < len(self.keys) and time.time() < deadline:
            self.poll(0.2)
        return len(self.state) == len(self.keys)

    def poll(self, wait=0.02):
        """Read every datagram that is waiting (blocks for at most `wait` seconds)."""
        self.sock.settimeout(wait)
        try:
            while True:
                data, _ = self.sock.recvfrom(65536)
                if data[:4] == b"RREF":
                    for offset in range(5, len(data) - 7, 8):
                        index, value = struct.unpack_from("<if", data, offset)
                        if 0 <= index < len(self.keys):
                            self.state[self.keys[index]] = value
                self.sock.settimeout(0.0)
        except (socket.timeout, BlockingIOError):
            pass

    def set(self, dataref, value):
        self.sock.sendto(struct.pack("<4sxf500s", b"DREF", float(value), dataref.encode()), self.address)

    def command(self, name):
        self.sock.sendto(b"CMND\x00" + name.encode(), self.address)

    def close(self):
        """Hand the controls back to the pilot and stop the data stream."""
        self.set(OVERRIDE, 0)
        self._subscribe(0)
        self.sock.close()
