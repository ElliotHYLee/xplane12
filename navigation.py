"""Runway geometry and the circuit flown around it.

Positions are expressed in a runway frame:
    along : metres from the start end of the runway, positive in the takeoff direction
    right : metres to the right of the centreline, looking in the takeoff direction
Courses are "relative": 0 = runway direction, 90 = to the right, 180 = back the other way.
"""
import math
import re

M2FT = 3.28084


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class Runway:
    def __init__(self, name, lat, lon, far_lat, far_lon, displaced_m, width_m):
        self.name = name
        self.lat, self.lon = lat, lon
        self.displaced_m = displaced_m      # landing threshold, metres in from the end
        self.width_m = width_m
        phi = math.radians(lat)
        self.m_per_deg_lat = 111132.92 - 559.82 * math.cos(2 * phi) + 1.175 * math.cos(4 * phi)
        self.m_per_deg_lon = 111412.84 * math.cos(phi) - 93.5 * math.cos(3 * phi)
        north = (far_lat - lat) * self.m_per_deg_lat
        east = (far_lon - lon) * self.m_per_deg_lon
        self.length_m = math.hypot(north, east)
        self.heading = math.degrees(math.atan2(east, north)) % 360.0     # true
        self._cos = math.cos(math.radians(self.heading))
        self._sin = math.sin(math.radians(self.heading))

    def position(self, lat, lon):
        """(along, right) in metres for a latitude and longitude."""
        north = (lat - self.lat) * self.m_per_deg_lat
        east = (lon - self.lon) * self.m_per_deg_lon
        return north * self._cos + east * self._sin, -north * self._sin + east * self._cos

    def course(self, relative):
        """True course for a course relative to the runway direction."""
        return (self.heading + relative) % 360.0


def cross_track(along, right, line_along, line_right, relative_course):
    """Metres to the right of a line through (line_along, line_right) on a relative course."""
    c = math.radians(relative_course)
    return -(along - line_along) * math.sin(c) + (right - line_right) * math.cos(c)


def find_runway(apt_dat, lat, lon, heading):
    """Find the runway the aircraft is lined up on, from X-Plane's airport data file.

    Returns a Runway whose start end is behind the aircraft, or None.
    """
    with open(apt_dat, "rb") as handle:
        data = handle.read()
    for match in re.finditer(rb"^100 [^\r\n]*", data, re.MULTILINE):
        f = match.group().split()
        if len(f) < 21:
            continue
        try:
            width = float(f[1])
            ends = [(f[8].decode(), float(f[9]), float(f[10]), float(f[11])),
                    (f[17].decode(), float(f[18]), float(f[19]), float(f[20]))]
        except ValueError:
            continue
        if abs(ends[0][1] - lat) > 0.2 or abs(ends[0][2] - lon) > 0.3:
            continue
        for near, far in (ends, ends[::-1]):
            runway = Runway(near[0], near[1], near[2], far[1], far[2], near[3], width)
            along, right = runway.position(lat, lon)
            if (-60.0 <= along <= runway.length_m + 60.0 and abs(right) <= max(width, 40.0)
                    and abs(wrap180(runway.heading - heading)) < 20.0):
                return runway
    return None


class Circuit:
    """A rectangular circuit: upwind, crosswind, downwind, base, final."""

    def __init__(self, runway, side=+1, pattern_ft=1000.0, width_m=1800.0, final_m=2750.0,
                 aim_past_threshold_m=250.0, slope_deg=3.0):
        self.runway = runway
        self.side = side                    # +1 = turns to the right, -1 = to the left
        self.pattern_ft = pattern_ft        # circuit height above the runway
        self.width_m = width_m              # distance of the downwind leg from the runway
        self.tan_slope = math.tan(math.radians(slope_deg))
        self.aim_along = runway.displaced_m + aim_past_threshold_m     # touchdown aim point
        self.base_along = self.aim_along - final_m                     # where the base leg is
        # Flight-path distance from the aim point at which the descent must begin.
        self.descent_path_m = pattern_ft / M2FT / self.tan_slope
        corners = 275.0                     # the two turns cut this much off the square path
        path_from_base_turn = width_m + final_m - corners
        self.descent_along = self.base_along + (self.descent_path_m - path_from_base_turn)

    def downwind_offset(self, along, right):
        """Metres to the right of the downwind line."""
        return cross_track(along, right, 0.0, self.side * self.width_m, 180.0)

    def base_offset(self, along, right):
        """Metres to the right of the base-leg line."""
        return cross_track(along, right, self.base_along, 0.0, -90.0 * self.side)
