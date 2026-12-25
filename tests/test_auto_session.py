"""Photos must be saved without anyone remembering to start a session."""

from __future__ import annotations

import importlib
import json
import threading
import time
from types import SimpleNamespace

import pytest

from gcs.companion.camera import FakeCamera, PiCameraModule3
from gcs.companion.camera_guard import CameraBusy, CameraNotResponding, GuardedCamera
from gcs.companion.capture import CaptureSession, PhotoQueue

_svc = importlib.import_module("gcs.companion.service")

ARMED = 128
LOITER, AUTO, RTL = 5, 3, 6


class Msg(SimpleNamespace):
    def get_type(self):
        return self.kind

    def get_srcComponent(self):
        return getattr(self, "component", 1)


def heartbeat(armed, mode=LOITER, **kw):
    return Msg(kind="HEARTBEAT", type=2, base_mode=ARMED if armed else 0,
               custom_mode=mode, **kw)


def trigger(index=1):
    return Msg(kind="CAMERA_FEEDBACK", lat=476062000, lng=-1223321000, alt_msl=100.0,
               alt_rel=50.0, yaw=90.0, roll=0.0, pitch=0.0, img_idx=index)


@pytest.fixture()
def worker(tmp_path, monkeypatch):
    monkeypatch.setattr(_svc, "PHOTO_ROOT", tmp_path)
    return _svc.CaptureWorker(FakeCamera())


def feed(worker, *messages):
    for msg in messages:
        worker._handle_photos(msg)
    assert worker.photos.flush(10)


def photos(root):
    """Photo count per session folder."""
    return {d.name: len(list((d / "images").glob("*.jpg"))) for d in root.iterdir()}


def test_whole_survey_needs_no_manual_step(worker, tmp_path):
    feed(worker, heartbeat(False), heartbeat(True), heartbeat(True, AUTO))
    feed(worker, *(trigger(i) for i in range(5)))
    feed(worker, heartbeat(True, RTL), heartbeat(False, RTL))
    assert worker.session is None
    assert list(photos(tmp_path).values()) == [5]


def test_nothing_starts_while_disarmed(worker, tmp_path):
    feed(worker, heartbeat(False), heartbeat(False, AUTO), heartbeat(False))
    assert worker.session is None
    assert photos(tmp_path) == {}


def test_each_flight_gets_its_own_folder(worker, tmp_path):
    """Even two flights within the same second, or with a repeated clock."""
    for _ in range(2):
        feed(worker, heartbeat(True), trigger(), heartbeat(False))
    assert list(photos(tmp_path).values()) == [1, 1]


def test_service_restarted_mid_flight_resumes_saving(worker, tmp_path):
    feed(worker, heartbeat(True, AUTO), trigger())
    assert list(photos(tmp_path).values()) == [1]


def test_entering_auto_restarts_a_stopped_session(worker):
    feed(worker, heartbeat(True))
    worker.end_session()
    feed(worker, heartbeat(True))
    assert worker.session is None
    feed(worker, heartbeat(True, AUTO))
    assert worker.session is not None


def test_trigger_with_no_session_is_not_dropped(worker, tmp_path):
    feed(worker, heartbeat(False), trigger(1), trigger(2))
    assert list(photos(tmp_path).values()) == [2]


def test_bench_shots_are_kept_out_of_the_flight(worker, tmp_path):
    feed(worker, heartbeat(False), trigger())
    bench = worker.session.directory.name
    feed(worker, heartbeat(True), trigger(), trigger(), heartbeat(False))
    counts = photos(tmp_path)
    assert counts.pop(bench) == 1
    assert list(counts.values()) == [2]


def test_manual_session_is_left_alone(worker, tmp_path):
    manual = worker.begin_session("by-hand", None)
    feed(worker, heartbeat(True), heartbeat(True, AUTO), trigger(), heartbeat(False))
    assert worker.session is manual
    assert photos(tmp_path) == {"by-hand": 1}


def test_other_devices_on_the_aircraft_do_not_end_the_session(worker):
    feed(worker, heartbeat(True), heartbeat(False, component=154))
    assert worker.session is not None


def test_disk_failure_does_not_escape(worker, monkeypatch, caplog):
    def full(*_a, **_k):
        raise OSError("No space left on device")

    monkeypatch.setattr(_svc, "CaptureSession", full)
    feed(worker, heartbeat(True), trigger())
    assert "No space left" in caplog.text


def test_reused_name_never_overwrites(tmp_path):
    first = CaptureSession(FakeCamera(), tmp_path, name="flight")
    (first.images_dir / "IMG_0001.jpg").write_bytes(b"precious")
    second = CaptureSession(FakeCamera(), tmp_path, name="flight")
    assert second.directory.name == "flight_2"
    assert (first.images_dir / "IMG_0001.jpg").read_bytes() == b"precious"


def test_the_message_loop_drives_sessions(worker, monkeypatch, tmp_path):
    """The real pump, not just the handler, must save photos."""
    messages = [heartbeat(True, AUTO), trigger(), heartbeat(False)]
    for m in messages:
        m.get_srcSystem = lambda: 1

    def recv_match(**_):
        if messages:
            return messages.pop(0)
        worker._stop.set()

    worker._link = SimpleNamespace(
        target_system=1, recv_match=recv_match,
        mav=SimpleNamespace(
            command_long_send=lambda *_: None, param_request_read_send=lambda *_: None
        ),
    )
    worker._pump()
    assert worker.photos.flush(10)
    assert worker.session is None
    assert list(photos(tmp_path).values()) == [1]


def records(session):
    return [json.loads(line) for line in session.manifest_path.read_text().splitlines()]


def test_slow_camera_does_not_hold_up_the_flight_controller_link(worker):
    worker.camera.capture_delay_s = 0.5
    worker._handle_photos(heartbeat(True, AUTO))
    started = time.monotonic()
    for i in range(5):
        worker._handle_photos(trigger(i))
    assert time.monotonic() - started < 0.3
    assert worker.photos.flush(10)


def test_late_photos_are_recorded_as_missed_not_mislabelled(worker):
    """Triggers outpacing the camera must not build up an ever-longer delay."""
    worker.camera.capture_delay_s = 0.12
    worker.photos = PhotoQueue(max_delay_s=0.1)
    worker._handle_photos(heartbeat(True, AUTO))
    session = worker.session
    for i in range(10):
        worker._handle_photos(trigger(i))
        time.sleep(0.06)
    assert worker.photos.flush(10)

    rows = records(session)
    missed = [r for r in rows if r["error"]]
    assert len(rows) == session.stats.triggers == 10
    assert missed and all("too slow" in r["error"] and r["file"] is None for r in missed)
    assert 3 <= session.stats.captured < 10


def test_photos_still_queued_at_disarm_are_saved(worker, tmp_path):
    worker.camera.capture_delay_s = 0.1
    for msg in (heartbeat(True, AUTO), trigger(1), trigger(2), heartbeat(False)):
        worker._handle_photos(msg)
    assert worker.session is None
    assert worker.photos.flush(10)
    assert list(photos(tmp_path).values()) == [2]


def test_failures_are_logged_and_visible_after_landing(worker, caplog, monkeypatch):
    worker.camera.fail_every = 1
    feed(worker, heartbeat(True, AUTO), trigger(), heartbeat(False))
    assert "simulated camera failure" in caplog.text

    monkeypatch.setattr(_svc, "worker", worker)
    status = _svc.status()
    assert status["session"] is None
    assert status["last_session"]["failed"] == 1


def test_manual_stop_waits_for_outstanding_photos(worker):
    worker.camera.capture_delay_s = 0.1
    worker.begin_session("by-hand", None)
    worker._handle_photos(trigger())
    assert worker.end_session(wait_s=10).stats.captured == 1


def test_replaced_session_is_reported(worker):
    first = worker.begin_session("one", None)
    worker.begin_session("two", None)
    assert worker.last_session is first


def test_photos_are_forced_to_disk(worker, monkeypatch):
    """Power is often cut right after landing."""
    synced = []
    capture = importlib.import_module("gcs.companion.capture")
    real = capture.os.fsync
    monkeypatch.setattr(capture.os, "fsync", lambda fd: (synced.append(fd), real(fd)))
    feed(worker, heartbeat(True), trigger())
    assert len(synced) >= 2  # the photo and its manifest line


# -- lost triggers ------------------------------------------------------------


def log_of(directory):
    return [json.loads(line) for line in (directory / "captures.jsonl").read_text().splitlines()]


def restart(worker):
    """A new service process, with the old one's files still on the card."""
    worker.photos.flush(10)
    return _svc.CaptureWorker(FakeCamera())


def test_a_jump_in_image_numbers_is_counted_as_missed(worker):
    feed(worker, heartbeat(True, AUTO), trigger(1), trigger(2), trigger(6))
    stats = worker.session.stats
    assert (stats.triggers, stats.captured, stats.failed) == (6, 3, 3)
    lost = [r for r in log_of(worker.session.directory) if r["file"] is None]
    assert [r["image_index"] for r in lost] == [3, 4, 5]
    assert all(r["lat"] is None and "never reached the Pi" in r["error"] for r in lost)


def test_image_numbers_wrap_round(worker):
    feed(worker, heartbeat(True, AUTO), trigger(65534), trigger(1))
    assert worker.session.stats.failed == 2


def test_a_flight_controller_restart_is_not_a_loss(worker):
    feed(worker, heartbeat(True, AUTO), trigger(500), trigger(1), trigger(2))
    assert worker.session.stats.failed == 0


def test_both_camera_messages_for_one_trigger_make_one_photo(worker):
    second = Msg(kind="CAMERA_IMAGE_CAPTURED", lat=476062000, lon=-1223321000, alt=100000,
                 relative_alt=50000, q=[1, 0, 0, 0], image_index=1, capture_result=1)
    feed(worker, heartbeat(True, AUTO), trigger(1), second, trigger(2))
    assert worker.session.stats.triggers == 2


# -- flights split by a restart -----------------------------------------------


def test_a_restart_in_the_air_continues_the_same_flight(worker):
    feed(worker, heartbeat(True, AUTO), trigger(1), trigger(2))
    first = worker.session
    again = restart(worker)
    feed(again, heartbeat(True, AUTO), trigger(5), trigger(6))
    second = again.session
    assert second.directory != first.directory
    assert (second.info.flight, second.info.part) == (first.info.flight, 2)
    assert second.stats.failed == 2  # images 3 and 4
    summary = _svc._session_summary(second)
    assert (summary["flight_captured"], summary["flight_missed"], summary["part"]) == (4, 2, 2)


def test_a_second_restart_still_counts_the_whole_flight(worker):
    feed(worker, heartbeat(True, AUTO), trigger(1))
    again = restart(worker)
    feed(again, heartbeat(True, AUTO), trigger(3))
    third = restart(again)
    feed(third, heartbeat(True, AUTO), trigger(4))
    summary = _svc._session_summary(third.session)
    assert (summary["flight_captured"], summary["flight_missed"], summary["part"]) == (3, 1, 3)


def test_a_trigger_before_the_first_heartbeat_still_continues_the_flight(worker):
    feed(worker, heartbeat(True, AUTO), trigger(1), trigger(2))
    again = restart(worker)
    feed(again, trigger(5), heartbeat(True, AUTO), trigger(6))
    session = again.session
    assert session.info.part == 2 and session.info.armed
    assert (session.stats.captured, session.stats.failed) == (2, 2)


def test_first_ever_trigger_before_a_heartbeat_stays_in_the_flight(worker, tmp_path):
    feed(worker, trigger(1), heartbeat(True, AUTO), trigger(2))
    assert list(photos(tmp_path).values()) == [2]
    assert worker.session.info.armed


def test_a_restart_after_landing_starts_a_new_flight(worker):
    feed(worker, heartbeat(True), trigger(1), heartbeat(False))
    again = restart(worker)
    feed(again, heartbeat(False), heartbeat(True), trigger(2))
    assert again.session.info.part == 1
    assert again.session.earlier is None


def test_a_new_flight_after_a_power_cut_is_not_joined_to_the_old_one(worker):
    """Both computers lost power, so the aircraft's image numbers start again."""
    feed(worker, heartbeat(True, AUTO), *(trigger(i) for i in range(1, 6)))
    again = restart(worker)
    feed(again, heartbeat(True, AUTO), trigger(1), trigger(2))
    assert again.session.info.part == 1
    assert again.session.stats.failed == 0
    assert _svc._session_summary(again.session)["flight_captured"] == 2


def test_a_half_written_log_does_not_stop_a_restart(worker):
    feed(worker, heartbeat(True, AUTO), trigger(1), trigger(2))
    with worker.session.manifest_path.open("ab") as handle:
        handle.write(b'{"seq": 3, "fi')
    again = restart(worker)
    feed(again, heartbeat(True, AUTO), trigger(3))
    assert again.session.info.part == 2
    assert again.session.stats.failed == 0


def test_the_plan_is_kept_with_the_photos(worker):
    worker.survey_plan = {"waypoints": [[1, 2], [3, 4]], "altitude_m": 40}
    feed(worker, heartbeat(True))
    assert not (worker.session.directory / "plan.json").exists()  # not a survey yet
    feed(worker, heartbeat(True, AUTO))
    saved = json.loads((worker.session.directory / "plan.json").read_text())
    assert saved == worker.survey_plan


# -- delay --------------------------------------------------------------------


def test_each_photo_records_its_delay(worker):
    worker.guard.camera.capture_delay_s = 0.15
    feed(worker, heartbeat(True, AUTO), trigger(1), trigger(2))
    first, second = log_of(worker.session.directory)
    assert first["delay_s"] < 0.1
    assert second["delay_s"] >= 0.1  # waited for the first
    assert first["capture_s"] >= 0.15


# -- a camera that hangs ------------------------------------------------------


class HangingCamera(FakeCamera):
    """Never returns from a capture until released."""

    def __init__(self):
        super().__init__()
        self.release = threading.Event()

    def capture(self):
        self.release.wait(30)


def until(condition, timeout_s=5.0):
    deadline = time.monotonic() + timeout_s
    while not condition():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.01)


def test_triggers_are_counted_while_the_camera_hangs(worker):
    camera = HangingCamera()
    worker.guard = GuardedCamera(camera, lambda: camera, timeout_s=30)
    worker._handle_photos(heartbeat(True, AUTO))
    for i in range(1, 6):
        worker._handle_photos(trigger(i))
    assert worker.session.stats.triggers == 5
    assert worker.session.stats.pending == 5
    camera.release.set()


def test_a_hung_camera_is_reported_restarted_and_used_again(worker):
    hung, healthy = HangingCamera(), FakeCamera()
    opening = threading.Event()

    def reopen():
        opening.wait(5)
        return healthy

    worker.guard = GuardedCamera(hung, reopen, timeout_s=0.2)
    feed(worker, heartbeat(True, AUTO), trigger(1), trigger(2))
    status = worker.guard.status()
    assert not status["ok"] and "did not respond" in status["problem"]
    assert worker.session.stats.failed == 2

    opening.set()
    until(lambda: worker.guard.status()["ok"])
    assert worker.guard.status()["restarts"] == 1
    feed(worker, trigger(3))
    assert worker.session.stats.captured == 1
    hung.release.set()


def test_a_late_frame_from_a_hung_camera_never_appears_as_a_photo(worker, tmp_path):
    """Otherwise it could be offloaded with no position."""
    class Late(HangingCamera):
        def capture(self):
            super().capture()
            return FakeCamera.capture(self)

    late = Late()
    worker.guard = GuardedCamera(late, FakeCamera, timeout_s=0.2)
    feed(worker, heartbeat(True, AUTO), trigger(1))
    late.release.set()
    until(lambda: late.captures == 1)
    time.sleep(0.1)
    assert list(photos(tmp_path).values()) == [0]


def test_a_camera_that_keeps_failing_is_restarted():
    healthy = FakeCamera()
    guard = GuardedCamera(FakeCamera(fail_every=1), lambda: healthy)
    for _ in range(3):
        with pytest.raises(RuntimeError):
            guard.capture()
    until(lambda: guard.camera is healthy and guard.status()["ok"])


def test_a_failed_restart_is_retried():
    attempts = []

    def reopen():
        attempts.append(1)
        if len(attempts) < 3:
            raise RuntimeError("no camera found")
        return FakeCamera()

    guard = GuardedCamera(HangingCamera(), reopen, timeout_s=0.05, retry_every_s=0.01)
    with pytest.raises(CameraNotResponding):
        guard.capture()
    until(lambda: guard.status()["ok"])
    assert len(attempts) == 3


def test_a_real_camera_is_never_replaced_by_the_simulated_one():
    class RealCamera:
        def capture(self):
            time.sleep(1)

        def close(self):
            pass

    guard = GuardedCamera(RealCamera(), FakeCamera, timeout_s=0.05, retry_every_s=0.01)
    with pytest.raises(CameraNotResponding):
        guard.capture()
    time.sleep(0.2)
    assert not guard.status()["ok"]


def test_preview_never_delays_a_photo(tmp_path):
    camera = HangingCamera()
    guard = GuardedCamera(camera, lambda: camera, timeout_s=5)
    photo = threading.Thread(target=lambda: guard.capture(), daemon=True)
    photo.start()
    until(guard._busy.locked)
    with pytest.raises(CameraBusy):
        guard.capture_preview_bytes()
    camera.release.set()


def test_a_camera_fault_sends_nothing_to_the_flight_controller(worker):
    """What the aircraft does about it is the pilot's decision."""
    sent = []

    class Link:
        def __getattr__(self, name):
            sent.append(name)
            raise AssertionError(f"used the link: {name}")

    worker._link = Link()
    worker.guard = GuardedCamera(HangingCamera(), FakeCamera, timeout_s=0.05)
    feed(worker, heartbeat(True, AUTO), trigger(1), trigger(2))
    until(lambda: worker.guard.status()["ok"])
    assert sent == []


# -- faults the simulated camera cannot show ----------------------------------


class StuckPicamera2:
    """Like picamera2 after its cable works loose: stop() waits behind the capture."""

    def __init__(self):
        self.queue_clear = threading.Event()
        self.released = False

    def cancel_all_and_flush(self):
        self.queue_clear.set()

    def capture_request(self, *_a, **_k):
        self.queue_clear.wait(30)

    def stop(self):
        self.queue_clear.wait(30)
        raise RuntimeError("camera frontend has timed out")

    def close(self):
        self.released = True


def test_a_stuck_pi_camera_is_released_so_it_can_be_opened_again(tmp_path):
    camera = PiCameraModule3.__new__(PiCameraModule3)
    camera._camera = StuckPicamera2()

    def reopen():
        if not camera._camera.released:
            raise RuntimeError("Camera __init__ sequence did not complete.")
        healthy = PiCameraModule3.__new__(PiCameraModule3)
        healthy._camera = StuckPicamera2()
        return healthy

    guard = GuardedCamera(camera, reopen, timeout_s=0.3, retry_every_s=0.01)
    with pytest.raises(CameraNotResponding):
        guard.capture()
    until(lambda: guard.status()["ok"])
    assert camera._camera.released


def test_reopening_that_hangs_is_tried_again():
    attempts, release = [], threading.Event()
    abandoned = FakeCamera()

    def reopen():
        attempts.append(1)
        if len(attempts) == 1:
            release.wait(10)
            return abandoned
        return FakeCamera()

    guard = GuardedCamera(HangingCamera(), reopen, timeout_s=0.05, retry_every_s=0.01,
                          open_timeout_s=0.1)
    with pytest.raises(CameraNotResponding):
        guard.capture()
    until(lambda: guard.status()["ok"])
    release.set()
    until(lambda: abandoned.closed)  # so it does not hold the camera


def test_the_service_restarts_only_for_a_camera_that_once_worked():
    def no_camera():
        raise RuntimeError("no camera found")

    gave_up = []
    broke = GuardedCamera(HangingCamera(), no_camera, timeout_s=0.05, retry_every_s=0.01,
                          give_up=lambda: gave_up.append("broke"))
    GuardedCamera(None, no_camera, retry_every_s=0.01, give_up=lambda: gave_up.append("absent"))
    with pytest.raises(CameraNotResponding):
        broke.capture()
    until(lambda: gave_up)
    time.sleep(0.2)
    assert gave_up == ["broke"]


def test_service_restart_only_happens_under_systemd(monkeypatch):
    exits = []
    monkeypatch.setattr(_svc.os, "_exit", exits.append)
    monkeypatch.delenv("INVOCATION_ID", raising=False)
    _svc._restart_service()
    assert exits == []
    monkeypatch.setenv("INVOCATION_ID", "abc")
    _svc._restart_service()
    assert exits == [1]


def test_the_service_does_not_restart_while_a_land_is_being_sent(monkeypatch):
    exits = []
    monkeypatch.setattr(_svc.os, "_exit", exits.append)
    monkeypatch.setenv("INVOCATION_ID", "abc")
    order = _svc.UrgentOrder("LAND", time.monotonic(), None)
    monkeypatch.setattr(_svc.worker, "_urgent", order)
    waiting = threading.Thread(target=_svc._restart_service, daemon=True)
    waiting.start()
    time.sleep(0.4)
    assert exits == []
    order.state = "confirmed"
    waiting.join(5)
    assert exits == [1]


def test_a_missing_camera_does_not_stop_the_service_starting(tmp_path, monkeypatch):
    monkeypatch.setattr(_svc, "PHOTO_ROOT", tmp_path)
    attempts = []

    def reopen():
        attempts.append(1)
        raise RuntimeError("no camera found")

    worker = _svc.CaptureWorker(None, reopen)
    feed(worker, heartbeat(True, AUTO), trigger(1))
    assert not worker.guard.status()["ok"]
    assert worker.session.stats.failed == 1
    until(lambda: attempts)


def test_catching_up_on_lost_triggers_does_not_cost_live_photos(worker, monkeypatch):
    """Each trip to the SD card takes time, so 98 of them would."""
    real = _svc.os.fsync
    monkeypatch.setattr("gcs.companion.capture.os.fsync",
                        lambda fd: (time.sleep(0.03), real(fd))[1])
    feed(worker, heartbeat(True, AUTO), trigger(1), trigger(100))
    feed(worker, trigger(101), trigger(102))
    stats = worker.session.stats
    assert (stats.captured, stats.failed) == (4, 98)

    worker.photos.max_delay_s = 0.5
    worker._handle_photos(trigger(201))
    worker._handle_photos(trigger(202))
    assert worker.photos.flush(10)
    assert (stats.captured, stats.failed) == (6, 196)


def test_a_restart_after_a_gap_does_not_count_the_gap_twice(worker):
    feed(worker, heartbeat(True, AUTO), trigger(1), trigger(5))
    again = restart(worker)
    feed(again, heartbeat(True, AUTO), trigger(6))
    assert again.session.stats.failed == 0
    assert _svc._session_summary(again.session)["flight_missed"] == 3


def test_a_photo_held_up_by_a_preview_is_missed_not_mislabelled(worker):
    class SlowPreview(FakeCamera):
        def capture_preview_bytes(self):
            time.sleep(1.0)
            return b""

    worker.guard = GuardedCamera(SlowPreview(), FakeCamera, timeout_s=5)
    worker.photos.max_delay_s = 0.3
    feed(worker, heartbeat(True, AUTO))
    preview = threading.Thread(target=worker.guard.capture_preview_bytes)
    preview.start()
    until(worker.guard._busy.locked)
    feed(worker, trigger(1))
    preview.join()
    assert (worker.session.stats.captured, worker.session.stats.failed) == (0, 1)


def test_no_preview_while_armed(monkeypatch):
    monkeypatch.setattr(_svc.worker.vehicle, "armed", True)
    with pytest.raises(_svc.HTTPException) as refused:
        _svc.camera_preview()
    assert refused.value.status_code == 503


# -- reading a setting --------------------------------------------------------


class ParamLink:
    """Answers a parameter read, after another device answers wrongly."""

    target_system = 1

    def __init__(self, value=1.0, ignore=0):
        self.value, self.ignore = value, ignore
        self.sent, self.inbox = [], []
        self.mav = self

    def __getattr__(self, name):
        raise AssertionError(f"only a read is allowed, not {name}")

    def command_long_send(self, _s, _c, command, _n, message, *_):
        assert (command, message) == (512, 148)  # which board it is

    def param_request_read_send(self, system, component, name, index):
        if name != b"CAM_AUTO_ONLY":
            return  # the service asks about other settings too
        self.sent.append((system, component, name, index))
        if len(self.sent) > self.ignore:
            for component, value in ((154, 9.0), (1, self.value)):
                self.inbox.append(Msg(kind="PARAM_VALUE", component=component,
                                      param_id="CAM_AUTO_ONLY", param_value=value))
            self.inbox.append(trigger(1))

    def recv_match(self, **_):
        time.sleep(0.005)
        return self.inbox.pop(0) if self.inbox else None


@pytest.fixture()
def pumping(worker, monkeypatch):
    def start(link):
        monkeypatch.setattr(Msg, "get_srcSystem", lambda self: 1, raising=False)
        monkeypatch.setattr(worker.telemetry, "update", lambda link: None)
        monkeypatch.setattr(worker.telemetry, "note", lambda msg: None)
        worker._link = link
        worker.link_status.connected = True
        threading.Thread(target=worker._pump, daemon=True).start()
        return worker

    yield start
    worker._stop.set()


def test_reading_a_setting_does_not_cost_a_photo(pumping):
    worker = pumping(ParamLink(value=1.0, ignore=1))  # the first request goes missing
    assert worker.read_param("CAM_AUTO_ONLY") == 1.0
    until(lambda: worker.session and worker.session.stats.captured == 1)


def test_a_setting_that_is_never_answered_is_unknown(pumping):
    worker = pumping(ParamLink(ignore=99))
    assert worker.read_param("CAM_AUTO_ONLY", timeout_s=0.2) is None


def test_a_setting_cannot_be_read_without_a_link(worker):
    assert worker.read_param("CAM_AUTO_ONLY") is None
