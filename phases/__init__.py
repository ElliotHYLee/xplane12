"""One module per phase of the flight.

Every phase has the same shape:
    name            label printed in the progress lines
    start(f)        called once when the phase begins
    step(f, dt)     called 20 times a second; sets the controls and
                    returns True when the phase is finished
`f` is the Flight object from main.py (aircraft state, autopilot, runway, circuit).
"""
from .takeoff import Takeoff
from .climb import Climb
from .cruise import Cruise
from .turn import Turn
from .approach import Approach
from .flare import Flare
from .rollout import Rollout

ALL = [Takeoff, Climb, Cruise, Turn, Approach, Flare, Rollout]
