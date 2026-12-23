"""Ground control station for the 7-inch Deadcat mapping platform."""

import os

# Always speak MAVLink 2. Otherwise pymavlink guesses from the first byte it
# reads, and a serial port opened mid-message can lock it to MAVLink 1, which
# cannot carry a geofence. pymavlink reads this when imported, so it is set here,
# before any other module in this package can import it.
os.environ.setdefault("MAVLINK20", "1")

__version__ = "0.1.0"
