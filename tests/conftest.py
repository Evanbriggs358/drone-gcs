"""Load our package before pymavlink, as the real programs do.

``gcs/__init__.py`` selects MAVLink 2, which only works if it runs first.
"""

import gcs  # noqa: F401
