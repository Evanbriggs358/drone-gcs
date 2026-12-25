"""Let the service listen to the flight controller without being able to change it.

For the second link test. The check is on the bytes about to be written, so it covers
every part of the program, and pymavlink itself.
"""

from __future__ import annotations

import logging
import struct
import threading
from collections import Counter

from pymavlink.dialects.v20 import ardupilotmega as mavlink

log = logging.getLogger(__name__)

#: Asks for one kind of reading at a given rate. Not saved by the flight controller.
SET_RATE = mavlink.MAV_CMD_SET_MESSAGE_INTERVAL
#: Asks for the value of one setting.
READ_SETTING = mavlink.MAVLINK_MSG_ID_PARAM_REQUEST_READ
#: Asks for one message, once. Only allowed for the board and firmware details.
SEND_ONCE = mavlink.MAV_CMD_REQUEST_MESSAGE


def describe(data: bytes) -> tuple[str, bool]:
    """What a message about to be sent is, and whether it only asks for information."""
    if len(data) > 12 and data[0] == 0xFD:
        if len(data) != data[1] + (25 if data[2] & 1 else 12):  # 13 more when signed
            return "more or less than one message", False
        kind, body = int.from_bytes(data[7:10], "little"), data[10:]
    elif len(data) > 8 and data[0] == 0xFE:
        if len(data) != data[1] + 8:
            return "more or less than one message", False
        kind, body = data[5], data[6:]
    else:
        return "unknown bytes", False
    if kind == READ_SETTING:
        return "read a setting", True
    if kind == mavlink.MAVLINK_MSG_ID_COMMAND_LONG and len(body) >= 30:
        command = int.from_bytes(body[28:30], "little")
        if command == SET_RATE:
            return "ask for readings", True
        wanted = struct.unpack("<f", body[:4])[0]
        if command == SEND_ONCE and wanted == mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION:
            return "ask which board it is", True
        return f"command {command}", False
    message = mavlink.mavlink_map.get(kind)
    return message.msgname if message else f"message {kind}", False


class WatchOnly:
    """Counts what was sent, and refuses anything that does more than ask."""

    def __init__(self) -> None:
        self.sent: Counter[str] = Counter()
        self.blocked: Counter[str] = Counter()
        self._lock = threading.Lock()

    def guard(self, link) -> None:
        write = link.write

        def careful_write(data):
            what, allowed = describe(bytes(data))
            with self._lock:
                (self.sent if allowed else self.blocked)[what] += 1
            if not allowed:
                log.warning("watch only: did not send %s", what)
                return None
            return write(data)

        link.write = careful_write

    def as_dict(self) -> dict:
        with self._lock:
            return {"sent": dict(self.sent), "blocked": dict(self.blocked)}
