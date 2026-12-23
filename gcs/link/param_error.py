"""Read the flight controller's "that parameter does not exist" reply.

ArduCopter 4.7 answers a request for an unknown parameter with PARAM_ERROR. The
pymavlink release this project uses does not know that message: it hands over the raw
bytes, without checking them or saying who sent them. So both are done here. A newer
pymavlink that does know it works too, as the bytes are the same.
"""

from __future__ import annotations

from dataclasses import dataclass

from pymavlink.generator.mavcrc import x25crc

MESSAGE_ID = 345
#: From the message definition in the mavlink version ArduCopter 4.7.3 is built with.
CRC_EXTRA = 209
DOES_NOT_EXIST = 1

_MAVLINK2 = 0xFD
_HEADER = 10
#: param_index (2), target system, target component, name (16), error.
_PAYLOAD = 21


@dataclass(frozen=True)
class ParamError:
    system: int
    component: int
    name: str
    error: int


def parse_param_error(msg) -> ParamError | None:
    """The reply in this message, or None if it is anything else or is damaged."""
    if msg.get_type() not in (f"UNKNOWN_{MESSAGE_ID}", "PARAM_ERROR"):
        return None
    frame = bytes(msg.get_msgbuf() or b"")
    if len(frame) < _HEADER + 2 or frame[0] != _MAVLINK2:
        return None
    end = _HEADER + frame[1]
    if int.from_bytes(frame[7:10], "little") != MESSAGE_ID or len(frame) < end + 2:
        return None
    if x25crc(frame[1:end] + bytes([CRC_EXTRA])).crc != int.from_bytes(
        frame[end:end + 2], "little"
    ):
        return None
    payload = frame[_HEADER:end].ljust(_PAYLOAD, b"\0")  # trailing zeros are not sent
    return ParamError(
        system=frame[5],
        component=frame[6],
        name=payload[4:20].split(b"\0")[0].decode("ascii", "replace"),
        error=payload[20],
    )
