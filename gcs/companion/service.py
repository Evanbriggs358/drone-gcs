"""Companion computer service.

Runs on the Raspberry Pi as a systemd unit, started at boot. Replaces the
previous workflow of SSHing in and launching a script by hand.

Responsibilities:

- Hold the MAVLink connection to the flight controller.
- Capture and geotag a photo whenever the autopilot triggers the camera.
- Expose health, live status, and the captured photos over HTTP so the ground
  station can check readiness before flight and offload afterwards.

Designed for an intermittent link (HARDWARE.md finding 1): the capture loop is
entirely independent of whether the ground station is connected. Photos are
written to the Pi's own storage and served on request. Losing WiFi costs the
live status, never the imagery.
"""

from __future__ import annotations

import hashlib
import json
import logging
import os
import shutil
import threading
import time
import uuid
from contextlib import contextmanager
from dataclasses import asdict, dataclass, field
from pathlib import Path

from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import FileResponse, JSONResponse, Response
from pydantic import BaseModel, Field

from ..link.counter import LinkCounter
from ..link.param_error import DOES_NOT_EXIST, parse_param_error
from ..link.state import (
    BATTERY_CELLS,
    CRITICAL_CELL_V,
    LOW_CELL_V,
    REAL_BATTERY_CELLS,
    FRESH_S,
    THROTTLE_SETTINGS,
    VehicleState,
    apply_message,
    not_airborne_because,
    throttle_position,
)
from ..link.streams import AUTOPILOT, TelemetryRequester
from ..link.watch_only import WatchOnly
from .camera import Camera, open_camera
from .camera_guard import CameraBusy, GuardedCamera
from .capture import (
    CameraFeedbackTrigger,
    CaptureService,
    CaptureSession,
    DistanceTrigger,
    PhotoQueue,
    TriggerEvent,
)
from .sessions import EarlierParts, SessionNames, find_interrupted, load_info
from .terrain import SrtmTileCache, handle_terrain_request

log = logging.getLogger(__name__)

#: Where captured flights are stored on the Pi.
PHOTO_ROOT = Path(os.environ.get("DRONE_PHOTO_ROOT", Path.home() / "flights"))

#: MAVLink endpoint for the flight controller. The Pi talks to it over a
#: serial UART. A network address means a MAVLink router, or SITL when testing.
FC_ENDPOINT = os.environ.get("DRONE_FC_ENDPOINT", "/dev/serial0")
FC_BAUD = int(os.environ.get("DRONE_FC_BAUD", "921600"))

#: Set when running off-hardware, so a laptop can exercise the service.
USE_FAKE_CAMERA = os.environ.get("DRONE_FAKE_CAMERA", "").lower() in {"1", "true", "yes"}
#: Set when the flight controller is a simulator. Its address cannot tell us: a real
#: one behind a MAVLink router on the Pi has a local address too.
SIMULATOR = os.environ.get("DRONE_SIMULATOR", "").lower() in {"1", "true", "yes"}

#: For bench tests of the link: ask for readings, and refuse everything else.
WATCH_ONLY = os.environ.get("DRONE_WATCH_ONLY", "").lower() in {"1", "true", "yes"}


#: The drone's own board, by the number ArduPilot gave it: the Matek H7A3-SLIM. It is built
#: into the firmware for that board, and a simulator reports 0. Checked on the real one.
REAL_BOARD_ID = 1149
#: Only a simulator has this parameter. Firmware for another board may say it does not
#: exist, which also proves it is real, but 4.7.3 on the Matek does not answer at all.
SIMULATOR_PARAM = "SIM_SPEEDUP"
#: How often to ask, until there is an answer, and when to give up. Pre-flight asks again.
ASK_IF_SIMULATOR_EVERY_S = 1.0
ASK_IF_SIMULATOR_TIMES = 5
#: How long pre-flight waits for the answer. Long enough to ask more than once.
SIMULATOR_ANSWER_S = 2.5

#: A jump in the autopilot's image numbers up to this size means lost triggers. A
#: larger one, or a step backwards, means the flight controller restarted.
MAX_LOST_TRIGGERS = 1000

#: Speed for returning home, when the aircraft has none of its own set. The same as
#: ArduCopter's default, so uploading a slow survey does not change the return.
RETURN_SPEED_MS = 10.0

#: How long to wait for the first heartbeat on a new connection.
FIRST_HEARTBEAT_S = 10.0
#: Requests in flight at once. More would risk overrunning the flight controller's
#: serial port, which has no DMA.
REQUEST_WINDOW = 4

#: How long to wait for the aircraft to report a new flight mode, and how often to
#: repeat the command in case it was lost on the way.
MODE_CONFIRM_S = 5.0
MODE_RESEND_S = 1.0

#: A flight button that takes longer than this to arrive is refused. The WiFi can hold
#: one back, and by then the pilot may have pressed another or taken over.
MODE_LATE_S = 3.0

#: Land and Return are repeated until the aircraft reports them, and nothing on the page
#: but each other can replace them. They have commands of their own, so an answer to
#: Pause or Resume can never be taken for theirs.
URGENT = {"LAND": 21, "RTL": 20}  # MAV_CMD_NAV_LAND, MAV_CMD_NAV_RETURN_TO_LAUNCH
_BUTTON = {"LAND": "Land", "RTL": "Return"}

#: How often to ask for the settings that say where the throttle stick is.
ASK_THROTTLE_EVERY_S = 3.0

#: Names this run of the service, because its clock starts again with each one.
CLOCK_ID = uuid.uuid4().hex


def _clock() -> dict:
    """This computer's own clock, which the ground station times its buttons by."""
    return {"id": CLOCK_ID, "s": time.monotonic()}

#: After a camera trigger, how long the camera is kept free for the next one.
PREVIEW_QUIET_S = 10.0
#: Longest to wait for the card when the service stops. The unit file allows more.
SAVE_ON_STOP_S = 60.0

#: Reconnect if the aircraft says nothing for this long. Heartbeats come at 1 Hz.
SILENT_LINK_S = 10.0


@dataclass
class UrgentOrder:
    """A Land or Return, kept up until the aircraft reports it or the pilot takes over."""

    name: str
    pressed_s: float
    #: Which press this was, so the ground station can safely ask about it again.
    press: str | None
    sent_s: float | None = None
    last_sent_s: float | None = None
    accepted_s: float | None = None
    problem: str = ""
    #: "sending", "confirmed" or "stopped".
    state: str = "sending"


def _from_autopilot(heartbeat) -> bool:
    from pymavlink import mavutil

    return (
        heartbeat.get_srcComponent() == AUTOPILOT
        and heartbeat.type != mavutil.mavlink.MAV_TYPE_GCS
    )


def _one_write_at_a_time(link) -> None:
    """Let a flight mode command go out while another thread is using the link.

    Without this, two messages written at once could be mixed together on the wire.
    """
    lock, write = threading.Lock(), link.write

    def locked_write(data):
        with lock:
            return write(data)

    link.write = locked_write


class UploadRefused(Exception):
    """The aircraft is armed, or might be, so nothing may be written to it.

    Not a RuntimeError, so that nothing mistakes it for a failing link.
    """


class ModeRefused(RuntimeError):
    """This service will not send the mode change."""


def _raise_link_closed() -> None:
    raise ConnectionError("the flight controller link was closed")


@dataclass
class LinkStatus:
    connected: bool = False
    endpoint: str = FC_ENDPOINT
    last_message_s: float | None = None
    messages_received: int = 0
    error: str | None = None


class CaptureWorker:
    """Owns the MAVLink connection and the capture loop, on its own thread.

    Kept deliberately separate from the web layer: an HTTP request never blocks
    capture, and the loop keeps running whether or not anything is listening.
    """

    def __init__(self, camera: Camera | None, reopen_camera=None, give_up=None) -> None:
        self.guard = GuardedCamera(
            camera, reopen_camera or (lambda: camera), give_up=give_up
        )
        self.link_status = LinkStatus()
        self.link_quality = LinkCounter()
        self.watch_only = WatchOnly() if WATCH_ONLY else None
        self.vehicle = VehicleState()
        self.session: CaptureSession | None = None
        self.service: CaptureService | None = None
        #: True if the current session was started by the aircraft, not a person.
        self.session_automatic = False
        self._was_armed = False
        self._was_auto = False
        self._heard_autopilot = False
        #: The autopilot's image number on the last trigger seen, and its message.
        self._last_image: tuple[int, str] | None = None
        #: The survey last uploaded, kept with the photos of any flight in AUTO.
        self.survey_plan: dict | None = None
        self._idle_trigger = CameraFeedbackTrigger()
        #: Kept after closing, so failures are still visible once it has landed.
        self.last_session: CaptureSession | None = None
        self.photos = PhotoQueue()
        self._names: SessionNames | None = None
        self._interrupted: EarlierParts | None = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.RLock()
        self._link = None
        self._last_heard = 0.0
        #: Parameter values the flight controller has reported.
        self._params: dict[str, float] = {}
        #: The mission as reported: "count", and then each item by number.
        self._mission_replies: dict = {}
        self._query_lock = threading.Lock()
        #: The aircraft itself gave proof that it is not a simulator.
        self._says_real = False
        self._times_asked = 0
        self._asked_if_simulator = float("-inf")
        #: Counts mode commands, so an older one stops once a newer one is sent.
        self._mode_commands = 0
        self._mode_lock = threading.Lock()
        #: When the newest button was pressed.
        self._mode_pressed_s = float("-inf")
        #: Commands sent and not yet answered, oldest first, as (when, command number).
        self._mode_unanswered: list[tuple[float, int]] = []
        #: The last answer, as (command number, accepted).
        self._mode_answer: tuple[int, bool] = (0, False)
        self._last_answer_msg = None
        #: The newest Land or Return, whether or not it has finished.
        self._urgent: UrgentOrder | None = None
        #: Mode commands sent lately, and when the mode last changed without one of them.
        self._modes_sent: list[tuple[float, str]] = []
        self._pilot_changed_s = float("-inf")
        self._mode_seen: str | None = None
        self._heartbeat_seen_s = float("-inf")
        #: When it was last heard to be disarmed. A Land pressed before that is over.
        self._disarmed_s = float("-inf")
        self._armed_seen = False
        self._started_s = time.monotonic()
        self._asked_throttle_s = float("-inf")
        self._last_trigger_s = float("-inf")
        self.terrain = SrtmTileCache()
        self.telemetry = TelemetryRequester()

        # Only one thread may read the MAVLink connection at a time. The capture
        # pump reads continuously; request-driven protocols like mission upload
        # need exclusive access, or the pump consumes the MISSION_REQUEST
        # messages they are waiting for and the transfer hangs until timeout.
        self._io_lock = threading.Lock()

    @property
    def camera(self) -> Camera | None:
        return self.guard.camera

    # -- lifecycle ---------------------------------------------------------

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        with self._lock:
            self._session_names()  # now, so that no flight has to wait for the card
        self._thread = threading.Thread(target=self._run, name="capture", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=5.0)
        if not self.photos.flush(timeout_s=SAVE_ON_STOP_S):
            log.error("stopped with %d photos not saved", self.photos.saver.waiting)

    # -- sessions ----------------------------------------------------------

    def begin_session(
        self,
        name: str | None,
        trigger_distance_m: float | None,
        automatic: bool = False,
        armed: bool = False,
        earlier: EarlierParts | None = None,
    ) -> CaptureSession:
        """Start recording a flight. Any previous session is closed first."""
        with self._lock:
            session = CaptureSession(
                self.guard, PHOTO_ROOT, name=name, armed=armed, earlier=earlier,
                names=self._session_names(), disk=self.photos.saver.later,
            )
            trigger = (
                DistanceTrigger(trigger_distance_m)
                if trigger_distance_m
                else CameraFeedbackTrigger()
            )
            self.end_session()
            self.session = session
            self.service = CaptureService(session, trigger)
            self.session_automatic = automatic
            return session

    def end_session(self, wait_s: float = 0.0) -> CaptureSession | None:
        """Stop recording. Photos already triggered are still taken and saved."""
        with self._lock:
            finished, self.session, self.service = self.session, None, None
            if finished is not None:
                self.last_session = finished
                self.photos.finish(finished)
        if finished is not None and wait_s:
            self.photos.flush(wait_s)
        return finished

    def _begin_automatic_session(
        self, reason: str, earlier: EarlierParts | None = None
    ) -> CaptureSession:
        session = self.begin_session(
            None, None, automatic=True,
            armed=self._was_armed or earlier is not None, earlier=earlier,
        )
        log.info("photo session %s started: %s", session.directory.name, reason)
        return session

    def _session_names(self) -> SessionNames:
        """What was on the card when this service started. Read once: see SessionNames."""
        if self._names is None:
            self._names = SessionNames(PHOTO_ROOT)
            try:
                self._interrupted = find_interrupted(PHOTO_ROOT)
            except OSError:
                log.exception("could not look for an interrupted flight")
        return self._names

    def _resume_flight(self) -> EarlierParts | None:
        """The flight this service was on before it restarted, if there was one."""
        self._session_names()
        earlier, self._interrupted = self._interrupted, None  # it can only resume once
        if earlier is not None and earlier.last_image_index is not None:
            self._last_image = (earlier.last_image_index, "earlier part")
        return earlier

    def _follow_flight(self, heartbeat) -> None:
        """Start a session when the aircraft arms, and close it when it disarms.

        A session someone started by hand is left alone throughout: they may be
        flying manually with distance triggering, and they decide when it ends.
        """
        from pymavlink import mavutil

        armed = bool(heartbeat.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        auto = armed and heartbeat.custom_mode == _ALLOWED_MODES["AUTO"]
        was_armed, self._was_armed = self._was_armed, armed
        was_auto, self._was_auto = self._was_auto, auto
        first, self._heard_autopilot = not self._heard_autopilot, True

        if armed and not was_armed:
            # Replaces an automatic session left over from triggers on the bench,
            # so test shots are not mixed into the flight.
            if first and self.session is not None and self.session_automatic:
                # A trigger beat this heartbeat after a restart in mid-air.
                self.session.mark_armed()
                self.photos.saver.later(self.session.save_info)
            elif self.session is None or self.session_automatic:
                # Already armed the first time it is heard: this service started
                # in mid-air, so look for the flight it was on.
                earlier = self._resume_flight() if first else None
                self._begin_automatic_session(
                    f"continuing flight {earlier.info.flight} after a restart"
                    if earlier else "aircraft armed",
                    earlier,
                )
        elif auto and not was_auto:
            if self.session is None:
                self._begin_automatic_session("aircraft entered AUTO")
        elif was_armed and not armed:
            if self.session is not None and self.session_automatic:
                self.end_session()

        if auto and not was_auto and self.session and self.survey_plan:
            self.session.plan = self.survey_plan
            self.photos.saver.later(self.session.save_plan)

    def _is_duplicate(self, event: TriggerEvent) -> bool:
        """True if this trigger was already announced by the other camera message."""
        return (
            event.image_index is not None
            and self._last_image is not None
            and self._last_image[0] == event.image_index
            and self._last_image[1] not in (event.source, "earlier part")
        )

    def _find_lost_triggers(self, session: CaptureSession, event: TriggerEvent) -> list[int]:
        """Use the autopilot's image numbers to spot triggers that never arrived.

        It counts every photo it triggers, whether or not the Pi was listening, so
        a jump shows what was lost while the link was down or the service restarted.
        """
        if event.image_index is None:
            return []
        last, self._last_image = self._last_image, (event.image_index, event.source)
        if last is None:
            return []
        step = (event.image_index - last[0]) % 65536  # it is sent as 16 bits
        if 1 < step <= MAX_LOST_TRIGGERS:
            return [(last[0] + n) % 65536 for n in range(1, step)]
        if last[1] == "earlier part" and step != 1:
            # Its numbering started again, so this is not the interrupted flight.
            log.warning("image numbers restarted: treating this as a new flight")
            session.separate()
            self.photos.saver.later(session.save_info)
        return []

    def _handle_photos(self, msg) -> None:
        """Everything about photos for one message. Never raises.

        A full disk or a camera fault must not take down the flight controller
        link along with the photos.
        """
        try:
            # Held throughout so a session started by hand at the same moment is
            # not replaced. Photos themselves are taken on another thread.
            with self._lock:
                if msg.get_type() == "HEARTBEAT" and msg.get_srcComponent() == AUTOPILOT:
                    self._follow_flight(msg)

                trigger = self.service.trigger if self.service else self._idle_trigger
                event = trigger.feed(msg)
                if event is None or self._is_duplicate(event):
                    return
                # A photo with no session is a photo lost, so make one.
                session = self.session or self._begin_automatic_session(
                    "camera triggered with no session",
                    None if self._heard_autopilot else self._resume_flight(),
                )
                lost = self._find_lost_triggers(session, event)
                self.photos.submit(session, event)  # first: this one is urgent
                self._last_trigger_s = time.monotonic()
                if lost:
                    self.photos.submit_lost(
                        session, lost,
                        "the trigger never reached the Pi (link down or restarting)",
                    )
        except Exception:  # noqa: BLE001
            log.exception("photo handling failed")

    # -- loop --------------------------------------------------------------

    def _connect(self):
        from pymavlink import mavutil

        if FC_ENDPOINT.startswith(("tcp:", "udp:", "tcpin:")):
            link = mavutil.mavlink_connection(FC_ENDPOINT)
            # By default pymavlink ignores a cleanly closed socket and spins on
            # it forever, so a restarted MAVLink router would never be noticed.
            link.handle_eof = _raise_link_closed
        else:
            link = mavutil.mavlink_connection(FC_ENDPOINT, baud=FC_BAUD)
        _one_write_at_a_time(link)
        if self.watch_only:
            self.watch_only.guard(link)
        self.link_quality.new_connection()
        link.message_hooks.append(lambda _link, msg: self.link_quality.note(msg))
        # Also called for messages read by an upload, which the capture loop never sees.
        link.message_hooks.append(self._hear)
        return link

    def _hear(self, link, msg) -> None:
        """Keep up with what a flight button needs to know, whoever is reading the link."""
        if msg.get_srcSystem() != link.target_system or msg.get_srcComponent() != AUTOPILOT:
            return
        kind = msg.get_type()
        if kind in ("HEARTBEAT", "EXTENDED_SYS_STATE", "GLOBAL_POSITION_INT"):
            apply_message(self.vehicle, msg)
            if kind == "HEARTBEAT":
                now = time.monotonic()
                before, self._mode_seen = self._mode_seen, self.vehicle.mode
                if before not in (None, self._mode_seen):
                    self._note_mode_change(now)
                self._heartbeat_seen_s = now
                if self._armed_seen and not self.vehicle.armed:
                    self._disarmed_s = now
                self._armed_seen = self.vehicle.armed
        elif kind == "COMMAND_ACK" and msg.command in (_DO_SET_MODE, *URGENT.values()):
            if msg is self._last_answer_msg:
                return  # the capture loop passes on what this has already seen
            self._last_answer_msg = msg
            if msg.command != _DO_SET_MODE:
                order = self._urgent
                if order and order.sent_s and msg.command == URGENT[order.name]:
                    if msg.result == 0:  # MAV_RESULT_ACCEPTED
                        order.accepted_s = order.accepted_s or time.monotonic()
                    else:
                        order.problem = "the flight controller refused"
            elif self._mode_unanswered:
                _, command = self._mode_unanswered.pop(0)  # answered in the order sent
                self._mode_answer = (command, msg.result == 0)  # MAV_RESULT_ACCEPTED

    def _note_mode_change(self, now: float) -> None:
        """Remember a mode change that no recent button here explains."""
        # Heartbeats can go missing, so also anything sent since the last one.
        since = min(now - MODE_CONFIRM_S, self._heartbeat_seen_s)
        if not any(mode == self.vehicle.mode and when >= since
                   for when, mode in list(self._modes_sent)):
            self._pilot_changed_s = now

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self._link = self._connect()
                self.telemetry.reset()
                self._wait_for_autopilot(self._link)
                self.link_status.connected = True
                self.link_status.error = None
                self._pump()
            except Exception as error:  # noqa: BLE001 — reconnect forever
                self._drop_link(str(error))
                # A serial cable does not usually fail, but if it does the
                # service must recover on its own; nobody can SSH in mid-flight.
                self._stop.wait(3.0)

    def _wait_for_autopilot(self, link) -> None:
        """Return once the flight controller itself has been heard, or raise.

        pymavlink reports a timeout by returning None, and it also accepts
        heartbeats from gimbals and other ground stations.
        """
        deadline = time.monotonic() + FIRST_HEARTBEAT_S
        while (left := deadline - time.monotonic()) > 0 and not self._stop.is_set():
            msg = link.wait_heartbeat(timeout=min(left, 1.0))
            if msg is not None and _from_autopilot(msg):
                # Otherwise a ground station heard first could be the target.
                link.target_system = msg.get_srcSystem()
                return
        raise TimeoutError(
            f"no heartbeat from the flight controller in {FIRST_HEARTBEAT_S:.0f} s"
        )

    def _drop_link(self, reason: str) -> None:
        """Close the link so the next attempt gets the port to itself."""
        with self._io_lock:
            self.link_status.connected = False
            self.link_status.error = reason
            self._forget_aircraft()  # something else may answer next time
            link, self._link = self._link, None
            if link is not None:
                try:
                    link.close()
                except Exception:  # noqa: BLE001 — it is already broken
                    pass

    def require_disarmed(self) -> None:
        """Raise UploadRefused unless the aircraft has just said it is disarmed."""
        heard = self.vehicle.last_heartbeat_s
        if self.vehicle.armed:
            raise UploadRefused("the drone is armed. Land, disarm, then upload again")
        if heard is None or time.monotonic() - heard > FRESH_S:
            raise UploadRefused(
                "the drone has not said recently whether it is armed. Try again in a moment"
            )

    @contextmanager
    def exclusive_link(self):
        """Take sole use of the MAVLink connection, to write to a disarmed aircraft.

        The capture pump releases the lock between messages, so this is granted
        within a message interval. Telemetry and capture pause meanwhile, which
        is acceptable: these exchanges happen on the ground.
        """
        with self._io_lock:
            if self._link is None or not self.link_status.connected:
                raise RuntimeError("no link to the flight controller")
            self.require_disarmed()
            try:
                yield self._link
            finally:
                # Messages read by the caller were not seen by the pump.
                self._last_heard = time.monotonic()
                self.telemetry.resume()

    @property
    def aircraft(self) -> str:
        """"simulator", "real" or "unknown". Silence is never taken as an answer."""
        if SIMULATOR or SIMULATOR_PARAM in self._params:
            return "simulator"
        return "real" if self._says_real else "unknown"

    def wait_for_aircraft(self, timeout_s: float) -> str:
        """Give the aircraft a moment to say what it is."""
        self._times_asked = 0  # it may have given up
        deadline = time.monotonic() + timeout_s
        while self.aircraft == "unknown" and time.monotonic() < deadline:
            time.sleep(0.01)
        return self.aircraft

    def _forget_aircraft(self) -> None:
        self._says_real = False
        self._params.pop(SIMULATOR_PARAM, None)
        self._asked_if_simulator, self._times_asked = float("-inf"), 0
        for name in THROTTLE_SETTINGS:
            self._params.pop(name, None)

    @property
    def urgent(self) -> dict | None:
        """The newest Land or Return, for a page that was not open when it was pressed."""
        order = self._urgent
        return order and {"mode": order.name, "label": _BUTTON[order.name],
                          "state": order.state, "detail": order.problem}

    @property
    def throttle(self) -> str:
        return throttle_position(self.vehicle, self._params)

    def _ask_throttle_settings(self, link) -> None:
        """Reads only, and only until each one has been answered."""
        now = time.monotonic()
        if now - self._asked_throttle_s < ASK_THROTTLE_EVERY_S:
            return
        self._asked_throttle_s = now
        for name in THROTTLE_SETTINGS:
            if name not in self._params:
                link.mav.param_request_read_send(
                    link.target_system, AUTOPILOT, name.encode(), -1
                )

    def _ask_if_simulator(self, link) -> None:
        """Ask a few times, until there is an answer. Reads only."""
        from pymavlink import mavutil

        now = time.monotonic()
        if (self.aircraft == "unknown"
                and self._times_asked < ASK_IF_SIMULATOR_TIMES
                and now - self._asked_if_simulator >= ASK_IF_SIMULATOR_EVERY_S):
            self._asked_if_simulator = now
            self._times_asked += 1
            link.mav.command_long_send(
                link.target_system, AUTOPILOT, mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0,
            )
            link.mav.param_request_read_send(
                link.target_system, AUTOPILOT, SIMULATOR_PARAM.encode(), -1
            )

    def _note_board(self, msg) -> None:
        board = msg.board_version >> 16
        if board == REAL_BOARD_ID:
            self._says_real = True
        else:
            log.warning("board number %d is not this drone's (%d)", board, REAL_BOARD_ID)

    def _note_missing_param(self, msg, link) -> bool:
        """Handle a "does not exist" reply. True if the message was one of those.

        pymavlink cannot say who sent it, so the usual checks do not apply to it.
        """
        reply = parse_param_error(msg)
        if reply is None:
            return False
        if (
            (reply.system, reply.component) == (link.target_system, AUTOPILOT)
            and reply.name == SIMULATOR_PARAM
            and reply.error == DOES_NOT_EXIST
        ):
            self._says_real = True
        return True

    def _press_urgent(self, name: str, pressed_s: float, press: str | None) -> dict:
        """Start a Land or Return, or look in on one already going."""
        with self._mode_lock:
            order = self._urgent
            known = order is not None and order.name == name and (
                order.state == "sending" or (press is not None and order.press == press)
            )
            if not known:
                if pressed_s < self._started_s:
                    raise ModeRefused(
                        f"{_BUTTON[name]} was not sent: the Pi's service has restarted since. "
                        "Press it again if you still want it"
                    )
                if order is not None and pressed_s < order.pressed_s:
                    raise ModeRefused(f"{_BUTTON[name]} was not sent: a newer button came first")
                if self._disarmed_s > pressed_s:
                    raise ModeRefused(
                        f"{_BUTTON[name]} was not sent: the drone has landed and disarmed "
                        "since you pressed it"
                    )
                if self._pilot_changed_s > pressed_s:
                    raise ModeRefused(
                        f"{_BUTTON[name]} was not sent: something else changed the mode to "
                        f"{self.vehicle.mode} at about the same time or since. Press it again "
                        "if you still want it"
                    )
                if order is not None and order.state == "sending":
                    order.state, order.problem = "stopped", "another button was pressed after this one"
                order = self._urgent = UrgentOrder(name, pressed_s, press)
                self._mode_pressed_s = max(self._mode_pressed_s, pressed_s)
                self._mode_commands += 1  # stops any Pause or Resume still being sent
                threading.Thread(
                    target=self._carry_out, args=(order,), name="urgent", daemon=True
                ).start()
        deadline = time.monotonic() + MODE_CONFIRM_S
        while order.state == "sending" and time.monotonic() < deadline:
            time.sleep(0.02)
        return {
            "mode": name, "confirmed": order.state == "confirmed",
            "sending": order.state == "sending", "current": self.vehicle.mode,
            "detail": order.problem or "the flight controller has not reported it yet",
        }

    def _carry_out(self, order: UrgentOrder) -> None:
        """Repeat a Land or Return until it is reported. Only the pilot, another Land or
        Return, or a disarmed aircraft ends it early."""
        started = time.monotonic()

        def finish(state: str, why: str = "") -> None:
            order.state, order.problem = state, why

        while not self._stop.is_set():
            try:
                with self._mode_lock:
                    if order.state != "sending":
                        return
                    now, heard = time.monotonic(), self.vehicle.last_heartbeat_s
                    fresh = heard is not None and now - heard < FRESH_S
                    if order.sent_s is not None and heard is not None and heard > order.sent_s:
                        if self.vehicle.mode == order.name:
                            # A Pause pressed before now was pressed too early to know.
                            self._mode_pressed_s = max(self._mode_pressed_s, now)
                            return finish("confirmed")
                        # What it accepted, it did. Any other mode now is the pilot's choice,
                        # even if it is the one it was in before.
                        if order.accepted_s is not None and heard > order.accepted_s:
                            return finish("stopped", "it was accepted, then something else "
                                                     "changed the mode")
                    if self._pilot_changed_s > order.pressed_s:
                        return finish("stopped", "something else changed the mode. Press it "
                                                 "again if you still want it")
                    if self._disarmed_s > order.pressed_s:
                        return finish("stopped", "the drone has disarmed")
                    if fresh and not self.vehicle.armed and now - started > MODE_CONFIRM_S:
                        return finish("stopped", "the drone is not armed")
                    link = self._link
                    if link is None or not self.link_status.connected:
                        order.problem = "no link to the flight controller"
                    elif order.accepted_s is None and (
                        order.last_sent_s is None or now - order.last_sent_s >= MODE_RESEND_S
                    ):
                        if order.problem.startswith("no link"):
                            order.problem = ""
                        order.last_sent_s = now
                        order.sent_s = order.sent_s or now
                        self._modes_sent = [*self._modes_sent[-9:], (now, order.name)]
                        link.mav.command_long_send(
                            link.target_system, AUTOPILOT, URGENT[order.name],
                            0, 0, 0, 0, 0, 0, 0, 0,
                        )
            except Exception as error:  # noqa: BLE001 — a failing link must not end it
                log.exception("could not send %s", order.name)
                order.problem = f"it could not be sent: {error}"
            time.sleep(0.02)

    def change_mode(
        self, name: str, pressed_s: float | None = None, press: str | None = None
    ) -> dict:
        """Send a flight mode, and report whether the aircraft says it is in it.

        ``pressed_s`` is when the button was pressed, by this computer's clock.

        Sent at once, whatever the camera or an upload is doing. The capture loop
        keeps reading meanwhile, so no camera trigger is missed.
        """
        from pymavlink import mavutil

        mavlink = mavutil.mavlink
        started, sent = time.monotonic(), None
        pressed_s = started if pressed_s is None else pressed_s
        if name in URGENT:
            return self._press_urgent(name, pressed_s, press)
        with self._mode_lock:
            if self._urgent is not None and self._urgent.state == "sending":
                raise ModeRefused(
                    f"{name} was not sent: {_BUTTON[self._urgent.name]} is still being sent. "
                    "Use your RC transmitter if you have changed your mind"
                )
            if started - pressed_s > MODE_LATE_S:
                raise ModeRefused(
                    f"{name} was not sent: it reached the Pi {started - pressed_s:.0f} s "
                    "late. Press it again if you still want it"
                )
            if pressed_s < self._mode_pressed_s:
                raise ModeRefused(f"{name} was not sent: a newer button came first")
            # Before it counts as the newest, so a refused Resume cannot end a Pause.
            if name == "AUTO" and (reason := not_airborne_because(self.vehicle)):
                raise ModeRefused(
                    f"AUTO was not sent: {reason}. In AUTO the drone could take off "
                    "by itself. Launch from your RC transmitter"
                )
            self._mode_pressed_s = pressed_s
            self._mode_commands += 1
            command, before = self._mode_commands, self.vehicle.mode

        def result(confirmed: bool, detail: str = "") -> dict:
            return {"mode": name, "confirmed": confirmed,
                    "current": self.vehicle.mode, "detail": detail}

        while True:
            now = time.monotonic()
            heard = self.vehicle.last_heartbeat_s
            answered, accepted = self._mode_answer[0] == command, self._mode_answer[1]
            # Only a report that arrived after the command counts.
            if sent is not None and heard is not None and heard > started:
                if self.vehicle.mode == name:
                    return result(True)
                if answered and not accepted:
                    return result(False, "the flight controller refused")
                if self.vehicle.mode != before:
                    return result(False, "something else changed the mode")
            if command != self._mode_commands:
                return result(False, "another button was pressed after this one")
            if now - started > MODE_CONFIRM_S:
                return result(False, "the flight controller did not report the new mode")
            # Never again once accepted: the pilot may have changed it since, and the
            # aircraft only reports its mode once a second.
            if sent is None or (not answered and now - sent >= MODE_RESEND_S):
                # Checked again before every send: it may have landed since.
                if name == "AUTO" and (reason := not_airborne_because(self.vehicle)):
                    return result(False, reason)
                link = self._link
                if link is None or not self.link_status.connected:
                    raise RuntimeError("no link to the flight controller")
                with self._mode_lock:  # so nothing can follow a Land or Return out
                    if command != self._mode_commands:
                        continue
                    self._mode_unanswered = [
                        s for s in self._mode_unanswered if now - s[0] < MODE_RESEND_S
                    ] + [(now, command)]
                    self._modes_sent = [*self._modes_sent[-9:], (now, name)]
                    link.mav.command_long_send(
                        link.target_system, AUTOPILOT, mavlink.MAV_CMD_DO_SET_MODE, 0,
                        mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, _ALLOWED_MODES[name],
                        0, 0, 0, 0, 0,
                    )
                    sent = time.monotonic()
            time.sleep(0.02)

    def is_recording(self, session: CaptureSession | None) -> bool:
        """True while this session may still gain photos."""
        if session is None:
            return False
        if session is not self.session:
            return not session.info.closed  # closed only after its last record
        # An automatic session can be left open after test shots on the bench.
        return (
            self.vehicle.armed
            or not self.session_automatic
            or session.stats.pending > 0
            or time.monotonic() - self._last_trigger_s < PREVIEW_QUIET_S
        )

    @property
    def power_off(self) -> dict:
        """Whether the Pi's power can be cut without losing a photo.

        "safe" is only ever said when nothing at all is left to do.
        """
        def answer(state: str, detail: str) -> dict:
            return {"state": state, "detail": detail}

        # Held so that disarming and closing the session are seen together or not at all.
        with self._lock:
            idle = self.photos.idle
            armed = self.vehicle.armed or self._was_armed
            recording = self.is_recording(self.session)
            heard = self._heard_autopilot and self.vehicle.last_heartbeat_s
        if not idle:
            return answer("saving", "photos are still being saved")
        if armed:
            return answer("armed", "the drone is armed")
        if recording:
            return answer("recording", "photos may still be taken")
        # The link counts as connected through several seconds of silence.
        if (not heard or not self.link_status.connected
                or time.monotonic() - heard > FRESH_S):
            return answer("unknown", "every photo is saved, but the flight controller is "
                                     "not answering, so the drone may still be armed")
        return answer("safe", "every photo is saved")

    def preview_blocked_because(self) -> str | None:
        """Survey photos come first: a preview holds the camera."""
        if self.vehicle.armed:
            return "no preview while armed: the camera is kept for photos"
        if self.is_recording(self.session) or self.is_recording(self.last_session):
            return "no preview while photos are being taken"
        return None

    def read_param(self, name: str, timeout_s: float = 3.0) -> float | None:
        """Ask the flight controller for one parameter. Reads only, never writes.

        The capture loop picks up the answer, so no camera trigger is missed
        while waiting. None if there is no link or no answer.
        """
        return self.read_params([name], timeout_s)[name]

    def read_params(self, names, timeout_s: float = 3.0) -> dict[str, float | None]:
        """Read several parameters at once. None for any that are not answered."""
        with self._query_lock:
            for name in names:
                self._params.pop(name, None)
            self._ask(
                names, self._params, timeout_s,
                lambda link, name: link.mav.param_request_read_send(
                    link.target_system, AUTOPILOT, name.encode(), -1
                ),
            )
            return {name: self._params.get(name) for name in names}

    def read_mission(self, stall_s: float = 3.0, limit_s: float = 40.0) -> list | None:
        """The mission stored on the flight controller, or None if it cannot be read.

        Like read_param, this leaves the capture loop running, so heartbeats and
        camera triggers are still handled during a long mission.
        """
        from pymavlink import mavutil

        from ..link.mission import item_from_message

        kind = mavutil.mavlink.MAV_MISSION_TYPE_MISSION
        with self._query_lock:
            self._mission_replies = replies = {}
            deadline = time.monotonic() + limit_s
            self._ask(
                ["count"], replies, stall_s,
                lambda link, _: link.mav.mission_request_list_send(
                    link.target_system, AUTOPILOT, kind
                ),
            )
            if "count" not in replies:
                return None
            wanted = range(replies["count"].count)
            self._ask(
                wanted, replies, stall_s,
                lambda link, seq: link.mav.mission_request_int_send(
                    link.target_system, AUTOPILOT, seq, kind
                ),
                deadline,
            )
            if any(seq not in replies for seq in wanted):
                return None
            return [item_from_message(replies[seq]) for seq in wanted]

    def _ask(self, keys, replies, stall_s, send, deadline=float("inf")) -> None:
        """Request each key, repeating any that go missing, until all are answered.

        Stops early if nothing new arrives for ``stall_s``.
        """
        pending, asked = list(keys), {}
        progress = time.monotonic()
        while pending:
            now = time.monotonic()
            if now > deadline or now - progress > stall_s:
                return
            due = [k for k in pending[:REQUEST_WINDOW] if now - asked.get(k, -9.0) >= 1.0]
            if due:
                with self._io_lock:
                    if self._link is None or not self.link_status.connected:
                        return
                    for key in due:
                        send(self._link, key)
                        asked[key] = now
            time.sleep(0.01)
            left = [key for key in pending if key not in replies]
            if len(left) < len(pending):
                pending, progress = left, time.monotonic()

    def _pump(self) -> None:
        self._last_heard = time.monotonic()
        while not self._stop.is_set():
            with self._io_lock:
                # First, so these still run when the link has gone quiet.
                if time.monotonic() - self._last_heard > SILENT_LINK_S:
                    raise TimeoutError(
                        f"nothing heard from the flight controller for {SILENT_LINK_S:.0f} s"
                    )
                self.telemetry.update(self._link)
                self._ask_if_simulator(self._link)
                self._ask_throttle_settings(self._link)
                msg = self._link.recv_match(blocking=True, timeout=0.5)
                if msg is None or self._note_missing_param(msg, self._link):
                    continue
                if msg.get_srcSystem() != self._link.target_system:
                    continue

                self.link_status.messages_received += 1
                from_autopilot = msg.get_srcComponent() == AUTOPILOT
                if from_autopilot:
                    # A gimbal that is still talking does not make the link good.
                    self._last_heard = time.monotonic()
                    self.link_status.last_message_s = self._last_heard
                self.telemetry.note(msg)
                kind = msg.get_type()
                if from_autopilot or kind != "HEARTBEAT":
                    apply_message(self.vehicle, msg)

                if from_autopilot:
                    if kind == "PARAM_VALUE":
                        self._params[msg.param_id.strip("\x00")] = msg.param_value
                    elif kind == "AUTOPILOT_VERSION":
                        self._note_board(msg)
                    elif kind in ("COMMAND_ACK", "HEARTBEAT"):
                        self._hear(self._link, msg)
                    elif kind == "MISSION_COUNT" and msg.mission_type == 0:
                        self._mission_replies["count"] = msg
                    elif kind == "MISSION_ITEM_INT" and msg.mission_type == 0:
                        self._mission_replies[msg.seq] = msg

                if msg.get_type() == "TERRAIN_REQUEST":
                    handle_terrain_request(msg, self.terrain, self._link)

            self._handle_photos(msg)


# -- web layer -------------------------------------------------------------

app = FastAPI(title="drone-gcs companion", docs_url=None, redoc_url=None)


@app.middleware("http")
async def _refuse_when_watching(request: Request, call_next):
    """Say so at once. WatchOnly would stop it anyway, but without telling anybody."""
    if worker.watch_only is not None and request.method not in ("GET", "HEAD"):
        # 409, because the page keeps repeating Land and Return after other errors.
        return JSONResponse(status_code=409, content={
            "detail": "This is a link test. The service can only watch, so nothing was sent."})
    return await call_next(request)


def _restart_service() -> None:
    """End this process so systemd starts a fresh one, which rejoins the flight.

    Does nothing when run by hand, where nothing would start it again. The aircraft
    is not affected: it flies the mission from its own memory.
    """
    if os.environ.get("INVOCATION_ID"):  # set by systemd
        # A restart would forget a Land or Return that has not got through yet.
        while worker.urgent and worker.urgent["state"] == "sending":
            time.sleep(0.2)
        log.error("the camera could not be recovered: restarting the service")
        # Photos still in memory would be lost with this process.
        worker.photos.flush(timeout_s=SAVE_ON_STOP_S)
        os._exit(1)


# The real camera is opened in the background, so that the page and telemetry
# still come up, with a warning, when it is missing or broken.
worker = CaptureWorker(
    open_camera(fake=True) if USE_FAKE_CAMERA else None,
    reopen_camera=lambda: open_camera(fake=USE_FAKE_CAMERA),
    give_up=_restart_service,
)


_mdns_info = None


def _network_addresses() -> list[str]:
    """This computer's IPv4 addresses that others can reach."""
    import ifaddr  # installed with zeroconf

    return [
        ip.ip
        for adapter in ifaddr.get_adapters()
        for ip in adapter.ips
        if ip.is_IPv4 and not ip.ip.startswith("127.")
    ]


def _register_mdns(port: int = 8001) -> None:
    """Advertise the companion service so the GCS can find us automatically."""
    global _mdns_info
    try:
        from zeroconf import ServiceInfo, Zeroconf
        import socket

        # Not gethostbyname: on Raspberry Pi OS that answers 127.0.1.1.
        addresses = _network_addresses()
        if not addresses:
            return
        _mdns_info = (
            Zeroconf(),
            ServiceInfo(
                "_dronegcs._tcp.local.",
                f"drone-gcs-companion._dronegcs._tcp.local.",
                addresses=[socket.inet_aton(a) for a in addresses],
                port=port,
                properties={"path": "/health"},
            ),
        )
        _mdns_info[0].register_service(_mdns_info[1])
    except Exception:
        pass


def _unregister_mdns() -> None:
    global _mdns_info
    if _mdns_info is not None:
        try:
            _mdns_info[0].unregister_service(_mdns_info[1])
            _mdns_info[0].close()
        except Exception:
            pass
        _mdns_info = None


@app.on_event("startup")
def _startup() -> None:
    PHOTO_ROOT.mkdir(parents=True, exist_ok=True)
    # On a thread of its own. Here it would borrow the web server's event loop, and
    # then wait on that same loop for ever when told to stop.
    threading.Thread(target=_register_mdns, name="announce", daemon=True).start()
    _load_plan()
    worker.start()


@app.on_event("shutdown")
def _shutdown() -> None:
    worker.stop()  # first: it saves the photos still in memory
    _unregister_mdns()


class SessionRequest(BaseModel):
    name: str | None = None
    #: Set to trigger from the companion by distance instead of waiting for the
    #: flight controller. Only for manually flown surveys.
    trigger_distance_m: float | None = None


class MissionRequest(BaseModel):
    """A planned survey, ready to be written to the flight controller.

    The ground station plans; the companion uploads. Only the Pi has a wire to
    the flight controller, so every command reaches it through here.
    """

    #: Survey waypoints as [latitude, longitude] pairs.
    waypoints: list[tuple[float, float]]
    altitude_m: float
    #: Distance between shutter releases, from the planner rather than a guess.
    trigger_distance_m: float
    home: tuple[float, float] | None = None

    #: The fence as the map drew it, [latitude, longitude] pairs. Becomes the geofence
    #: exactly — not a hull of the waypoints — because a drawn boundary usually
    #: traces real obstacles.
    boundary: list[tuple[float, float]] | None = None
    #: The speed the survey was planned at. The mission sets it.
    ground_speed_ms: float = Field(default=8.0, gt=0, le=30)
    #: Write an inclusion fence and enable it, so the autopilot enforces the
    #: boundary itself with no link required.
    fence: bool = True
    #: Altitude ceiling. Defaults to the survey altitude plus headroom.
    fence_max_altitude_m: float | None = None


class PreflightRequest(BaseModel):
    #: The survey open on the ground station, to compare with what the aircraft holds.
    plan: MissionRequest | None = None
    estimated_photos: int = 0


def _simulated_reasons() -> list[str]:
    """Why this is not a real aircraft, in words a pilot can act on.

    A ground station reporting a healthy GPS lock is worthless — dangerous,
    even — if the healthy GPS belongs to a simulator. Nothing about the numbers
    themselves reveals that, so it has to be stated outright.
    """
    reasons = []
    if _camera_is_fake():
        reasons.append("the camera is simulated, not a real Pi Camera")
    if worker.aircraft == "simulator":
        reasons.append("the flight controller is a simulator, not an aircraft")
    return reasons


def _camera_is_fake() -> bool:
    return USE_FAKE_CAMERA or type(worker.camera).__name__ == "FakeCamera"


def _what_is_real() -> dict:
    """For the page's banner. No reasons does not mean real: see "aircraft"."""
    reasons = _simulated_reasons()
    return {
        "aircraft": worker.aircraft,
        "camera_is_fake": _camera_is_fake(),
        "simulated": bool(reasons),
        "simulated_reasons": reasons,
    }


@app.get("/health")
def health() -> dict:
    """Everything the pre-flight checklist needs to know about the Pi."""
    usage = shutil.disk_usage(PHOTO_ROOT if PHOTO_ROOT.exists() else Path.home())
    return {
        "service": "ok",
        "clock": _clock(),
        "camera": type(worker.camera).__name__,
        **_what_is_real(),
        "fc_endpoint": FC_ENDPOINT,
        "watch_only": worker.watch_only is not None,
        "free_disk_gb": round(usage.free / 1024**3, 1),
        "total_disk_gb": round(usage.total / 1024**3, 1),
        "link": asdict(worker.link_status),
        "capturing": worker.session is not None,
        "srtm_tiles": worker.terrain.available_tiles,
    }


@app.get("/preview")
def camera_preview() -> Response:
    """A single low-res JPEG frame from the camera. Never while it is needed."""
    if reason := worker.preview_blocked_because():
        raise HTTPException(503, reason)
    try:
        jpeg = worker.guard.capture_preview_bytes()
        return Response(content=jpeg, media_type="image/jpeg",
                        headers={"Cache-Control": "no-store"})
    except CameraBusy as error:
        raise HTTPException(503, str(error))
    except Exception as error:
        raise HTTPException(500, f"preview capture failed: {error}")


@app.get("/status")
def status() -> dict:
    """Live vehicle state and capture progress."""
    vehicle = worker.vehicle
    return {
        **_what_is_real(),
        "clock": _clock(),
        "link": asdict(worker.link_status),
        "link_quality": worker.link_quality.as_dict(),
        "watch_only": worker.watch_only.as_dict() if worker.watch_only else None,
        "camera": {**worker.guard.status(), "lens": getattr(worker.camera, "lens", None)},
        "saving": {**worker.photos.saver.status(), "power_off": worker.power_off},
        "vehicle": {
            "armed": vehicle.armed,
            "mode": vehicle.mode,
            "lat": vehicle.lat,
            "lon": vehicle.lon,
            "relative_alt_m": vehicle.relative_alt_m,
            "ground_speed_ms": vehicle.ground_speed_ms,
            "airspeed_ms": vehicle.airspeed_ms,
            "wind_speed_ms": vehicle.wind_speed_ms,
            "heading_deg": vehicle.heading_deg,
            "gps_fix": vehicle.gps_fix.name,
            "satellites": vehicle.satellites,
            "throttle": worker.throttle,
            "airborne": not_airborne_because(vehicle) is None,
            "hdop": vehicle.hdop,
            "battery_v": vehicle.battery_v,
            "battery_current_a": vehicle.battery_current_a,
            "battery_remaining_pct": vehicle.battery_remaining_pct,
            "mission_seq": vehicle.mission_current_seq,
            "messages": vehicle.messages[-20:],
        },
        "session": _session_summary(worker.session),
        "last_session": _session_summary(worker.last_session),
        "urgent": worker.urgent,
    }


def _session_summary(session: CaptureSession | None) -> dict | None:
    if session is None:
        return None
    return {
        "name": session.directory.name,
        "captured": session.stats.captured,
        "failed": session.stats.failed,
        "triggers": session.stats.triggers,
        "elapsed_s": round(session.stats.elapsed_s, 1),
        "last_error": session.stats.last_error,
        "pending": session.stats.pending,
        "unsaved": session.stats.unsaved,
        "quality": session.stats.quality.warnings(),
        # Totals for the whole flight, including folders from before a restart.
        "flight": session.info.flight,
        "part": session.info.part,
        "flight_captured": session.stats.captured
        + (session.earlier.captured if session.earlier else 0),
        "flight_missed": session.stats.failed
        + (session.earlier.missed if session.earlier else 0),
    }


@app.post("/session/start")
def start_session(request: SessionRequest) -> dict:
    session = worker.begin_session(request.name, request.trigger_distance_m)
    return {"name": session.directory.name, "directory": str(session.directory)}


@app.post("/session/stop")
def stop_session() -> dict:
    session = worker.end_session(wait_s=5.0)
    if session is None:
        raise HTTPException(409, "no session running")
    return {
        "name": session.directory.name,
        "captured": session.stats.captured,
        "failed": session.stats.failed,
    }


def _test_camera(simulator: bool, plan: dict | None = None) -> tuple[bool, str, str | None]:
    """Take a real photo. Returns whether it worked, what to say, and any warning."""
    if worker.vehicle.armed:
        return False, "Not tested: the aircraft is armed, so the camera is kept for photos", None
    camera = worker.guard.status()
    if worker.camera is None or not camera["ok"]:
        return False, camera["problem"] or "Camera not detected", None
    try:
        detail, warning = worker.guard.test_photo(PHOTO_ROOT, plan)
    except CameraBusy:
        return False, "The camera is busy. Check again in a moment", None
    except Exception as error:  # noqa: BLE001 — reported, whatever it was
        return False, f"Test photo failed: {error}", None

    if getattr(worker.camera, "lens", "standard") != "standard":
        return False, ("This is the wide camera, but surveys are planned for the standard "
                       "one, so photos and lines would be spaced wrongly"), None
    if type(worker.camera).__name__ == "FakeCamera":
        if not simulator:
            return False, ("Simulated camera. It takes no real photos, and the flight "
                           "controller did not say it is a simulator"), None
        detail += ", from a simulated camera"
    return True, detail, warning


def _check_stored_mission(plan: MissionRequest | None) -> tuple[int, str | None]:
    """Compare the mission on the aircraft with the survey. Reads only.

    Returns its waypoint count, and what is wrong with it if anything is.
    """
    from ..link.mission import CMD_WAYPOINT, diff_missions

    if plan is None and worker.survey_plan:
        try:
            plan = MissionRequest(**worker.survey_plan)
        except ValueError:
            plan = None
    stored = worker.read_mission()
    if stored is None:
        return 0, "The mission on the aircraft could not be read"
    count = sum(item.command == CMD_WAYPOINT for item in stored if item.seq > 0)
    if len(stored) <= 1:
        return 0, "No mission on the aircraft. Upload the survey, then check again"
    if plan is None or "ground_speed_ms" not in plan.model_fields_set:
        return count, ("There is a mission on the aircraft, but no survey to compare it "
                       "with. Plan and upload one, then check again")
    try:
        wanted = _build_items(plan)
    except ValueError as error:
        return count, f"This plan could not be made into a mission: {error}"
    problems = diff_missions(wanted, stored)
    if problems:
        more = f", and {len(problems) - 1} more" if len(problems) > 1 else ""
        return count, ("The mission on the aircraft is not this survey. Upload it, then "
                       f"check again ({problems[0]}{more})")
    return count, None


@app.post("/preflight")
def preflight(request: PreflightRequest) -> dict:
    """Run the launch gate against live vehicle state and the Pi's own health."""
    from ..link.preflight import SETTINGS, run_preflight

    usage = shutil.disk_usage(PHOTO_ROOT if PHOTO_ROOT.exists() else Path.home())
    aircraft = worker.aircraft
    if worker.link_status.connected and not worker.vehicle.armed:
        aircraft = worker.wait_for_aircraft(SIMULATOR_ANSWER_S)
    camera_ok, camera_detail, camera_warning = _test_camera(
        aircraft == "simulator", request.plan.model_dump() if request.plan else None
    )
    settings, waypoints, mission_problem = {}, 0, "The mission could not be read"
    try:
        if worker.vehicle.armed:
            # Already a failure, and in flight the link is needed for other things.
            settings, mission_problem = None, "Not checked: the aircraft is armed"
        else:
            settings = worker.read_params(SETTINGS)
            waypoints, mission_problem = _check_stored_mission(request.plan)
    except Exception:  # noqa: BLE001 — a failing link must not hide the other checks
        log.exception("could not read from the flight controller")

    report = run_preflight(
        worker.vehicle,
        mission_waypoint_count=waypoints,
        mission_problem=mission_problem,
        mission_matches="this plan" if request.plan else "the last survey uploaded",
        companion_ready=worker.link_status.connected,
        companion_detail=(
            "Flight controller link up"
            if worker.link_status.connected
            else f"No link to the flight controller: {worker.link_status.error or 'not connected'}"
        ),
        camera_ready=camera_ok,
        camera_detail=camera_detail,
        camera_warning=camera_warning,
        free_disk_gb=usage.free / 1024**3,
        estimated_photos=request.estimated_photos,
        settings=settings,
        aircraft=aircraft,
    )

    return {
        "ready_to_arm": report.ready_to_arm,
        "summary": report.summary(),
        **_what_is_real(),
        "checks": [
            {
                "name": c.name,
                "passed": c.passed,
                "detail": c.detail,
                "severity": c.severity.value,
                "blocking": c.blocks_launch,
            }
            for c in report.checks
        ],
    }


@app.post("/mission/upload")
def upload_mission_endpoint(request: MissionRequest) -> dict:
    """Build an AUTO mission from planned waypoints and write it to the FC.

    Verified by reading it back; a rejected or mismatched upload raises rather
    than reporting a success the aircraft would not honour. Refused while armed.
    """
    items = _build_items(request)
    if BATTERY_CELLS != REAL_BATTERY_CELLS and worker.aircraft != "simulator":
        # A setting left over from the simulator would switch the low-battery return off.
        raise HTTPException(
            409,
            f"Nothing was uploaded: the Pi is set for a {BATTERY_CELLS}-cell battery, and the drone "
            f"has {REAL_BATTERY_CELLS}. Remove DRONE_BATTERY_CELLS from its settings and restart it",
        )
    try:
        worker.require_disarmed()
    except UploadRefused as reason:
        raise HTTPException(409, f"Nothing was uploaded: {reason}")
    try:
        return _write_survey(request, items)
    except UploadRefused as reason:
        raise HTTPException(
            409,
            "The upload was stopped part way, so the drone may hold a mix of old and new "
            f"settings. Do not fly it: {reason}",
        )


def _write_survey(request: MissionRequest, items: list) -> dict:
    from ..link.mission import diff_missions, download_mission, upload_mission

    # Before the mission: if this fails, the new survey must not be left on the
    # aircraft without its fence.
    fence = _upload_fence(request) if request.fence else None

    try:
        with worker.exclusive_link() as link:
            upload_mission(link, items)
            stored = download_mission(link)
    except (RuntimeError, TimeoutError) as error:
        raise HTTPException(502, f"upload failed: {error}")

    problems = diff_missions(items, stored)
    if problems:
        raise HTTPException(502, "mission readback did not match: " + "; ".join(problems))

    _remember_plan(request)

    result = {
        "items": len(items),
        "trigger_distance_m": request.trigger_distance_m,
        "ground_speed_ms": request.ground_speed_ms,
        "verified": True,
        "fence": fence,
    }

    result["failsafes"] = _set_failsafes(request.ground_speed_ms)

    return result


def _build_items(request: MissionRequest) -> list:
    """The mission commands for a survey. Pre-flight compares against these too."""
    from ..link.mission import build_mission
    from ..planning.grid import SurveyPlan, Waypoint

    waypoints = [
        Waypoint(lat=lat, lon=lon, alt_m=request.altitude_m)
        for lat, lon in request.waypoints
    ]
    plan = SurveyPlan(
        waypoints=waypoints,
        photo_points=[],
        line_count=len(waypoints) // 2,
        path_length_m=0.0,
        duration_s=0.0,
        area_m2=0.0,
        gsd_cm_per_px=0.0,
        photo_spacing_m=request.trigger_distance_m,
        line_spacing_m=0.0,
    )

    return build_mission(
        plan,
        trigger_distance_m=request.trigger_distance_m,
        home=tuple(request.home) if request.home else None,
        ground_speed_ms=request.ground_speed_ms,
    )


def _plan_file() -> Path:
    return PHOTO_ROOT / "survey_plan.json"


def _remember_plan(request: MissionRequest) -> None:
    """Keep the survey so photos can be checked against what was planned.

    On disk as well, so it survives this service restarting during the flight.
    """
    worker.survey_plan = {
        "waypoints": [list(w) for w in request.waypoints],
        "altitude_m": request.altitude_m,
        "trigger_distance_m": request.trigger_distance_m,
        "ground_speed_ms": request.ground_speed_ms,
        "home": list(request.home) if request.home else None,
    }
    try:
        _plan_file().write_text(json.dumps(worker.survey_plan), encoding="utf-8")
    except OSError:
        log.exception("could not save the survey plan")


def _load_plan() -> None:
    try:
        worker.survey_plan = json.loads(_plan_file().read_text(encoding="utf-8"))
    except (OSError, ValueError):
        pass


def _upload_fence(request: MissionRequest) -> dict:
    """Fence exactly the area that was drawn, and switch the fence on."""
    from ..link.fence import (
        FENCE_ACTION_RTL,
        FENCE_TYPE_ALT_AND_POLYGON,
        build_fence,
        contains,
        diff_fence,
        download_fence,
        upload_fence,
    )

    ceiling = request.fence_max_altitude_m or (request.altitude_m + 30.0)
    waypoints = [tuple(w) for w in request.waypoints]

    if not request.boundary:
        # Never guess one from the waypoints: it would reach past the drawn area.
        raise HTTPException(422, "no boundary was sent, so there is nothing to fence")
    fence = build_fence([tuple(v) for v in request.boundary], ceiling)

    # The boundary is only a safe fence if the flight actually fits inside
    # it. Uploading one that clips the mission would abort a good survey
    # partway through, which is how pilots learn to switch fences off.
    outside = [w for w in waypoints if not contains(fence, w)]
    if outside:
        raise HTTPException(
            422,
            f"{len(outside)} of {len(waypoints)} waypoints fall outside the "
            "drawn boundary, so this fence would abort the mission. Plan it again",
        )

    try:
        with worker.exclusive_link() as link:
            upload_fence(link, fence)
            stored = download_fence(link)

            problems = diff_fence(fence, stored)
            if problems:
                raise HTTPException(
                    502, "fence readback did not match: " + "; ".join(problems)
                )

            # Parameters, not mission items: the fence exists but does nothing
            # until the autopilot is told to act on it.
            applied = {
                "FENCE_ENABLE": _set_param(link, "FENCE_ENABLE", 1),
                "FENCE_TYPE": _set_param(link, "FENCE_TYPE", FENCE_TYPE_ALT_AND_POLYGON),
                "FENCE_ACTION": _set_param(link, "FENCE_ACTION", FENCE_ACTION_RTL),
                "FENCE_ALT_MAX": _set_param(link, "FENCE_ALT_MAX", ceiling),
            }
    except (RuntimeError, TimeoutError) as error:
        raise HTTPException(502, f"fence upload failed: {error}")

    unconfirmed = [name for name, ok in applied.items() if not ok]
    return {
        "vertices": fence.vertex_count,
        "margin_m": fence.margin_m,
        "max_altitude_m": ceiling,
        "verified": True,
        "enabled": not unconfirmed,
        "unconfirmed_parameters": unconfirmed,
    }


def _get_param(link, name: str, timeout: float = 4.0) -> float | None:
    """Read one parameter while holding the link. None if it is not answered."""
    link.mav.param_request_read_send(
        link.target_system, link.target_component, name.encode(), -1
    )
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = link.recv_match(type="PARAM_VALUE", blocking=True, timeout=1.0)
        if msg is not None and msg.param_id.strip("\x00") == name:
            return msg.param_value
    return None


def _set_param(link, name: str, value: float, timeout: float = 4.0) -> bool:
    """Set a parameter and confirm the echo. Silent failure otherwise."""
    from pymavlink import mavutil

    worker.require_disarmed()  # again: it may have been armed since the upload began
    link.mav.param_set_send(
        link.target_system, link.target_component, name.encode(),
        float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
    )
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = link.recv_match(type="PARAM_VALUE", blocking=True, timeout=1.0)
        if msg is not None and msg.param_id.strip("\x00") == name:
            return abs(msg.param_value - value) < max(0.01, abs(value) * 0.001)
    return False


def _raise_param(link, name: str, least: float) -> bool:
    """Make a setting at least this much. Never lowers it.

    If the drone does not say what it has now, nothing is written, because that could
    lower it. The upload then reports the setting as unconfirmed.
    """
    for _ in range(3):
        now = _get_param(link, name)
        if now is not None:
            return now >= least - 0.001 or _set_param(link, name, least)
    return False


def _set_failsafes(ground_speed_ms: float) -> dict:
    """Configure ArduPilot failsafe parameters for a mapping mission.

    These are onboard — the autopilot enforces them with no link required.
    """
    try:
        with worker.exclusive_link() as link:
            applied = {
                "FS_THR_ENABLE": _set_param(link, "FS_THR_ENABLE", 1),
                "FS_GCS_ENABLE": _set_param(link, "FS_GCS_ENABLE", 1),
                "FS_EKF_ACTION": _set_param(link, "FS_EKF_ACTION", 1),
                "BATT_FS_LOW_ACT": _set_param(link, "BATT_FS_LOW_ACT", 2),
                "BATT_FS_CRT_ACT": _set_param(link, "BATT_FS_CRT_ACT", 1),
                "BATT_LOW_VOLT": _raise_param(
                    link, "BATT_LOW_VOLT", LOW_CELL_V * BATTERY_CELLS),
                "BATT_CRT_VOLT": _raise_param(
                    link, "BATT_CRT_VOLT", CRITICAL_CELL_V * BATTERY_CELLS),
                # The mission sets the speed too, but the autopilot forgets that
                # when AUTO is left and re-entered, and falls back to this.
                "WP_SPD": _set_param(link, "WP_SPD", ground_speed_ms),
            }
            # Unset, the return home would use WP_SPD, so a slow survey would make
            # a low-battery return slow as well. A speed set by hand is kept.
            return_speed = _get_param(link, "RTL_SPEED_MS")
            if return_speed is not None and return_speed > 0:
                applied["RTL_SPEED_MS"] = True
            else:
                applied["RTL_SPEED_MS"] = _set_param(link, "RTL_SPEED_MS", RETURN_SPEED_MS)
    except (RuntimeError, TimeoutError):
        return {"set": False, "error": "could not reach the flight controller"}

    unconfirmed = [name for name, ok in applied.items() if not ok]
    return {"set": True, "unconfirmed": unconfirmed}


_DO_SET_MODE = 176  # MAV_CMD_DO_SET_MODE
_ALLOWED_MODES = {"AUTO": 3, "LOITER": 5, "RTL": 6, "LAND": 9, "BRAKE": 17}


class ModeRequest(BaseModel):
    mode: str
    #: When the button was pressed, by the clock in /status, and that clock's id.
    pressed_s: float
    clock: str
    #: Names one press of Land or Return, so asking again never starts another.
    press: str | None = None


@app.post("/mode")
def set_mode(request: ModeRequest) -> dict:
    """Switch the flight controller to a different flight mode.

    Only a short allowlist: BRAKE to pause, LOITER to hold position with the
    sticks live, RTL to come home, LAND to put it down now, and AUTO to resume, but
    only in the air.
    "confirmed" is true only once the aircraft itself reports the new mode. "sending"
    means a Land or Return is still being repeated, and will be until that happens.
    """
    name = request.mode.upper()
    if name not in _ALLOWED_MODES:
        raise HTTPException(400, f"mode must be one of {sorted(_ALLOWED_MODES)}")
    if request.clock != CLOCK_ID:
        raise HTTPException(412, "the Pi's service has restarted. Press the button again")
    try:
        return worker.change_mode(name, request.pressed_s, request.press)
    except ModeRefused as error:
        raise HTTPException(409, str(error))
    except Exception as error:  # noqa: BLE001 — the link can fail in many ways
        raise HTTPException(502, f"mode change failed: {error}")


@app.post("/arm")
def arm_refused() -> None:
    """Always refused. Arming belongs on the transmitter, in the pilot's hands, and a
    disarm sent in flight would drop the aircraft."""
    raise HTTPException(403, "Arm and disarm from your RC transmitter. This is switched off")


@app.get("/sessions")
def list_sessions() -> list[dict]:
    if not PHOTO_ROOT.is_dir():
        return []
    sessions = []
    recording = {s.directory.name for s in (worker.session, worker.last_session)
                 if worker.is_recording(s)}
    folders = [(d, load_info(d)) for d in PHOTO_ROOT.iterdir() if d.is_dir()]
    # Newest first, by our own count: the Pi's clock can be wrong.
    folders.sort(key=lambda f: (f[1].number if f[1] else 0, f[0].name), reverse=True)
    for directory, info in folders:
        images = directory / "images"
        photos = sorted(images.glob("*.jpg")) if images.is_dir() else []
        sessions.append({
            "name": directory.name,
            "photos": len(photos),
            "bytes": sum(p.stat().st_size for p in photos),
            "log": (directory / "captures.jsonl").is_file(),
            "active": directory.name in recording,
            "flight": info.flight if info else directory.name,
            "part": info.part if info else 1,
            # Recording never finished: the Pi lost power or stopped in the air.
            "cut_off": bool(info and info.armed and not info.closed),
        })
    return sessions


@app.get("/sessions/{name}/photos")
def list_photos(name: str) -> list[dict]:
    """Names and sizes, so the ground station can plan and verify an offload."""
    images = _session_dir(name) / "images"
    if not images.is_dir():
        return []
    return [
        {"name": p.name, "bytes": p.stat().st_size}
        for p in sorted(images.glob("*.jpg"))
    ]


def _check(path: Path, first: int | None) -> dict:
    """A file's size, and a checksum of all of it or of its first bytes."""
    digest, left = hashlib.sha256(), path.stat().st_size if first is None else first
    with path.open("rb") as handle:
        while left > 0 and (chunk := handle.read(min(left, 1024 * 1024))):
            digest.update(chunk)
            left -= len(chunk)
    return {"bytes": path.stat().st_size, "sha256": digest.hexdigest()}


@app.get("/sessions/{name}/photos/{filename}/check")
def check_photo_file(name: str, filename: str, first: int | None = None) -> dict:
    return _check(_photo_path(name, filename), first)


@app.get("/sessions/{name}/manifest/check")
def check_manifest(name: str, first: int | None = None) -> dict:
    return _check(_manifest_path(name), first)


@app.get("/sessions/{name}/plan/check")
def check_plan(name: str, first: int | None = None) -> dict:
    return _check(_plan_path(name), first)


@app.get("/sessions/{name}/photos/{filename}")
def get_photo(name: str, filename: str) -> FileResponse:
    return FileResponse(_photo_path(name, filename))


def _photo_path(name: str, filename: str) -> Path:
    path = (_session_dir(name) / "images" / filename).resolve()
    if not str(path).startswith(str(_session_dir(name).resolve())):
        raise HTTPException(400, "path escapes the session directory")
    if not path.is_file():
        raise HTTPException(404, "no such photo")
    return path


@app.get("/sessions/{name}/manifest")
def get_manifest(name: str) -> FileResponse:
    return FileResponse(_manifest_path(name), media_type="application/x-ndjson")


def _manifest_path(name: str) -> Path:
    path = _session_dir(name) / "captures.jsonl"
    if not path.is_file():
        raise HTTPException(404, "no manifest for this session")
    return path


@app.get("/sessions/{name}/plan")
def get_plan(name: str) -> FileResponse:
    return FileResponse(_plan_path(name), media_type="application/json")


def _plan_path(name: str) -> Path:
    path = _session_dir(name) / "plan.json"
    if not path.is_file():
        raise HTTPException(404, "no survey plan for this session")
    return path


def _session_dir(name: str) -> Path:
    directory = (PHOTO_ROOT / name).resolve()
    if not str(directory).startswith(str(PHOTO_ROOT.resolve())):
        raise HTTPException(400, "invalid session name")
    if not directory.is_dir():
        raise HTTPException(404, "no such session")
    return directory
