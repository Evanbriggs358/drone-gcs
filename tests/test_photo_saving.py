"""Photos wait in memory while the SD card stalls, and nothing gets lost or mixed up."""

from __future__ import annotations

import importlib
import json
import os
import sys
import threading
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from test_auto_session import AUTO, feed, heartbeat, log_of, trigger, until

from gcs.companion.camera import (
    EXPOSURE_STEPS,
    HIGHEST_GAIN,
    FakeCamera,
    Photo,
    PiCameraModule3,
    limit_exposure,
)
from gcs.companion.capture import PhotoQueue, PhotoSaver
from gcs.companion.geotag import read_geotag
from gcs.companion.photo_quality import QualityLog, blur_px, problems

_svc = importlib.import_module("gcs.companion.service")

PLAN = {"altitude_m": 40.0, "ground_speed_ms": 5.0, "waypoints": []}
GOOD = Photo(b"", exposure_s=1 / 2000, gain=1.0, brightness=110.0, white=0.0)


class Card:
    """Stands in for the SD card: every write to it can be held up."""

    def __init__(self, monkeypatch):
        self.stalls: list[float] = []
        self.free = threading.Event()
        self.free.set()
        real = os.fsync

        def fsync(handle):
            self.wait()
            if self.stalls:
                time.sleep(self.stalls.pop(0))
            real(handle)

        monkeypatch.setattr("gcs.companion.capture.os.fsync", fsync)
        for name in ("mkdir", "iterdir"):
            monkeypatch.setattr(Path, name, self.held(getattr(Path, name)))

    def wait(self):
        """On any thread at all, so that one which must not touch the card is caught."""
        self.free.wait(30)

    def held(self, real):
        def call(*args, **kwargs):
            self.wait()
            return real(*args, **kwargs)

        return call


@pytest.fixture()
def card(monkeypatch):
    return Card(monkeypatch)


@pytest.fixture()
def worker(tmp_path, monkeypatch):
    monkeypatch.setattr(_svc, "PHOTO_ROOT", tmp_path)
    worker = _svc.CaptureWorker(FakeCamera())
    worker.link_status.connected = True
    worker._session_names()  # as start() does
    return worker


def arm(worker, armed=True):
    worker.vehicle.armed = armed
    worker.vehicle.last_heartbeat_s = time.monotonic()
    worker._handle_photos(heartbeat(armed, AUTO))


def at(index):
    """A trigger somewhere different each time."""
    msg = trigger(index)
    msg.lat += index * 1000
    msg.yaw = float(index)
    return msg


def check_positions(directory, indexes):
    """Every photo holds the place and heading of its own trigger."""
    records = [r for r in log_of(directory) if r["file"]]
    assert [r["image_index"] for r in records] == list(indexes)
    for record in records:
        tag = read_geotag(directory / "images" / record["file"])
        assert tag.lat == pytest.approx((476062000 + record["image_index"] * 1000) / 1e7, abs=1e-7)
        assert tag.yaw_deg == pytest.approx(record["image_index"])


def test_two_six_second_stalls_delay_no_photo(worker, card):
    """Triggers at the planner's 1.5 s, on a card that stops twice for 6 s."""
    worker.guard.camera.capture_delay_s = 0.35  # as timed on the Pi
    arm(worker)
    assert worker.photos.flush(5)
    card.stalls = [6.0, 0.0, 0.0, 6.0]
    most, states = 0, set()
    started = time.monotonic()
    for index in range(1, 9):
        while time.monotonic() < started + (index - 1) * 1.5:
            most = max(most, worker.photos.saver.waiting)
            time.sleep(0.02)
        worker._handle_photos(at(index))
    session = worker.session
    arm(worker, False)
    while not worker.photos.idle:
        states.add(worker.power_off["state"])
        time.sleep(0.02)

    assert (session.stats.captured, session.stats.failed) == (8, 0)
    assert max(r["delay_s"] for r in log_of(session.directory)) < 0.3
    assert max(r["save_s"] for r in log_of(session.directory)) > 5.5
    assert most >= 3
    assert states == {"saving"}
    assert worker.power_off["state"] == "safe"
    check_positions(session.directory, range(1, 9))


def test_memory_is_limited_and_what_does_not_fit_is_recorded(worker, card):
    size = len(FakeCamera().capture().jpeg) + 2000  # with its position added
    worker.photos = PhotoQueue(max_delay_s=0.1, saver=PhotoSaver(limit_mb=3 * size / 1e6))
    arm(worker)
    assert worker.photos.flush(5)
    card.free.clear()
    session, most = worker.session, 0
    for index in range(1, 7):
        worker._handle_photos(at(index))
        until(lambda: worker.photos._camera.idle)
        most = max(most, worker.photos.saver.status()["waiting_mb"])
    assert worker.photos.saver.waiting == 3
    assert most <= 3 * size / 1e6 + 0.05
    assert session.stats.failed == 3

    card.free.set()
    assert worker.photos.flush(5)
    worker._handle_photos(at(7))  # and it carries on once there is room
    assert worker.photos.flush(5)
    check_positions(session.directory, [1, 2, 3, 7])
    missed = [r for r in log_of(session.directory) if not r["file"]]
    assert [r["image_index"] for r in missed] == [4, 5, 6]
    assert all("SD card is not keeping up" in r["error"] for r in missed)
    assert worker.photos.saver.status()["waiting_mb"] == 0


def test_a_photo_bigger_than_the_limit_is_still_taken(worker):
    worker.photos = PhotoQueue(saver=PhotoSaver(limit_mb=0.0001))
    arm(worker)
    feed(worker, at(1))
    feed(worker, at(2))
    assert worker.session.stats.captured == 2


def test_missed_triggers_do_not_wait_for_the_card_either(worker, card):
    worker.guard.camera.fail_every = 2
    arm(worker)
    assert worker.photos.flush(5)
    card.free.clear()
    for index in range(1, 5):
        worker._handle_photos(at(index))
    until(lambda: worker.photos._camera.idle)
    assert worker.session.stats.failed == 2 and worker.photos.saver.waiting == 2
    card.free.set()
    assert worker.photos.flush(5)
    check_positions(worker.session.directory, [1, 3])


def test_the_link_is_never_held_up_by_the_card(worker, card):
    """Arming makes a folder and AUTO writes the plan, which a stalled card would hold.

    A trigger read late would be given a photo of somewhere else, with no sign of it.
    """
    worker.survey_plan = PLAN
    card.free.clear()
    started = time.monotonic()
    worker._handle_photos(heartbeat(True))
    arm(worker)
    worker._handle_photos(at(1))
    assert time.monotonic() - started < 0.5
    until(lambda: worker.photos.saver.waiting == 1)
    card.free.set()
    assert worker.photos.flush(5)
    check_positions(worker.session.directory, [1])
    assert json.loads((worker.session.directory / "plan.json").read_text()) == PLAN


def test_a_photo_that_cannot_be_saved_is_reported(worker, monkeypatch):
    arm(worker)
    feed(worker, at(1))
    monkeypatch.setattr("gcs.companion.capture._move_to_disk",
                        lambda *_: (_ for _ in ()).throw(OSError("No space left on device")))
    feed(worker, at(2))
    summary = _svc._session_summary(worker.session)
    assert (summary["captured"], summary["failed"], summary["unsaved"]) == (1, 1, 1)
    assert "No space left" in summary["last_error"]
    assert worker.photos.idle and worker.photos.saver.waiting == 0
    assert "No space left" in log_of(worker.session.directory)[1]["error"]


def test_a_first_trigger_after_a_restart_in_the_air_does_not_wait_for_the_card(
    worker, card, monkeypatch
):
    arm(worker)
    feed(worker, at(1), at(2))
    again = _svc.CaptureWorker(FakeCamera())
    monkeypatch.setattr(again, "_run", lambda: None)
    again.start()  # reads the card once, before the flight controller is listened to
    card.free.clear()
    started = time.monotonic()
    again._handle_photos(at(3))
    assert time.monotonic() - started < 0.5
    card.free.set()
    assert again.photos.flush(5)
    assert again.session.info.part == 2
    assert again.session.info.flight == worker.session.info.flight
    check_positions(again.session.directory, [3])


def test_a_card_that_fails_once_does_not_cost_the_flight(worker, monkeypatch):
    real, failures = Path.mkdir, [OSError("I/O error")]

    def mkdir(self, *args, **kwargs):
        if failures:
            raise failures.pop()
        return real(self, *args, **kwargs)

    monkeypatch.setattr(Path, "mkdir", mkdir)
    arm(worker)
    feed(worker, at(1))
    check_positions(worker.session.directory, [1])
    assert worker.photos.saver.status()["failed_writes"] == 0  # nothing is missing


def test_a_flight_record_that_failed_once_is_written_later(worker, monkeypatch):
    """Without it, a restart in the air would not find the flight again."""
    real, failures = os.replace, [OSError("I/O error")]

    def replace_file(source, target):
        if failures:
            raise failures.pop()
        real(source, target)

    monkeypatch.setattr("gcs.companion.sessions.os.replace", replace_file)
    arm(worker)
    feed(worker, at(1))
    directory = worker.session.directory
    assert json.loads((directory / "session.json").read_text())["number"] == 1
    assert [d.name for d in directory.parent.iterdir()] == [directory.name]
    check_positions(directory, [1])


def test_an_interrupted_flight_is_resumed_only_once(worker):
    arm(worker)
    feed(worker, at(1))
    again = _svc.CaptureWorker(FakeCamera())
    feed(again, at(2))
    assert again.session.info.part == 2
    again.end_session()
    feed(again, at(3))
    assert (again.session.info.part, again.session.stats.failed) == (1, 0)


def test_folder_names_are_never_reused(worker, tmp_path):
    (tmp_path / "flight" / "images").mkdir(parents=True)  # made since the card was read
    first, second = (worker.begin_session("flight", None) for _ in range(2))
    assert worker.photos.flush(5)
    names = {first.directory.name, second.directory.name}
    assert len(names) == 2 and "flight" not in names
    assert first.info.flight == first.directory.name


# -- safe to power off ---------------------------------------------------------


def test_power_off_is_not_safe_until_all_is_done(worker, card):
    assert worker.power_off["state"] == "unknown"  # nothing heard from the drone yet
    arm(worker)
    assert worker.photos.flush(5)
    assert worker.power_off["state"] == "armed"
    card.free.clear()
    worker._handle_photos(at(1))
    arm(worker, False)
    until(lambda: worker.photos.saver.waiting == 1)
    assert worker.power_off["state"] == "saving"
    card.free.set()
    assert worker.photos.flush(5)
    until(lambda: worker.photos.idle)
    assert worker.power_off["state"] == "safe"
    worker.link_status.connected = False
    assert worker.power_off["state"] == "unknown"


def landed(worker):
    arm(worker)
    feed(worker, at(1))
    arm(worker, False)
    until(lambda: worker.photos.idle)
    assert worker.power_off["state"] == "safe"


def test_an_old_heartbeat_is_not_trusted_to_be_disarmed(worker):
    landed(worker)
    worker.vehicle.last_heartbeat_s -= 4
    assert worker.power_off["state"] == "unknown"


def test_it_is_not_safe_until_the_landing_has_been_dealt_with(worker):
    """The link's own hook sees the disarm before the session is closed."""
    landed(worker)
    arm(worker)
    worker._last_trigger_s = time.monotonic() - 60
    assert worker.photos.flush(5)
    worker.vehicle.armed = False
    assert worker.power_off["state"] == "armed"


def test_a_new_session_does_not_hide_lost_photos(worker, monkeypatch):
    arm(worker)
    with monkeypatch.context() as broken:
        broken.setattr("gcs.companion.capture._move_to_disk",
                       lambda *_: (_ for _ in ()).throw(OSError("card full")))
        feed(worker, at(1))
    arm(worker, False)
    feed(worker, at(2))
    status = worker.photos.saver.status()
    assert status["unsaved"] == 1 and "card full" in status["last_error"]


def test_a_photo_record_that_cannot_be_written_is_reported(worker, monkeypatch):
    arm(worker)
    assert worker.photos.flush(5)
    monkeypatch.setattr(worker.session, "_write",
                        lambda _: (_ for _ in ()).throw(OSError("card full")))
    feed(worker, at(1))
    status = worker.photos.saver.status()
    assert (status["failed_writes"], status["unsaved"]) == (1, 0)
    assert worker.photos.idle


def test_a_flight_counts_as_recording_until_its_last_record_is_written(worker, card):
    arm(worker)
    assert worker.photos.flush(5)
    session = worker.session
    card.free.clear()
    worker._handle_photos(at(1))
    arm(worker, False)
    assert worker.is_recording(session)
    card.free.set()
    until(lambda: not worker.is_recording(session))
    assert len(log_of(session.directory)) == 1


def test_it_counts_as_recording_between_the_photo_and_its_record(worker, monkeypatch):
    """An offload in that moment would miss the last record."""
    arm(worker)
    assert worker.photos.flush(5)
    session, free = worker.session, threading.Event()
    real = session._write
    monkeypatch.setattr(session, "_write", lambda entries: (free.wait(10), real(entries)))
    worker._handle_photos(at(1))
    arm(worker, False)
    until(lambda: session.stats.captured == 1)
    assert session.stats.pending == 0 and worker.is_recording(session)
    free.set()
    until(lambda: not worker.is_recording(session))


def test_disarming_and_closing_the_flight_are_seen_together(worker):
    arm(worker)
    feed(worker, at(1))
    seen = []
    with worker._lock:  # as the link thread does while it handles a message
        asker = threading.Thread(target=lambda: seen.append(worker.power_off["state"]))
        asker.start()
        asker.join(0.2)
        assert seen == []
        arm(worker, False)
    asker.join(5)
    assert seen[0] in ("saving", "safe")


def test_a_laptop_that_went_away_cannot_hold_up_the_shutdown(monkeypatch):
    import uvicorn

    from gcs.companion import __main__ as program

    given = {}
    monkeypatch.setattr(uvicorn, "run", lambda app, **kw: given.update(kw))
    monkeypatch.setattr(sys, "argv", ["companion"])
    monkeypatch.setattr("gcs.companion.crash_log.start", lambda: None)  # not the real log
    program.main()
    assert 0 < given["timeout_graceful_shutdown"] <= 10


def test_a_recording_started_by_hand_is_not_safe(worker):
    worker._handle_photos(heartbeat(False))
    worker.begin_session("by hand", None)
    assert worker.photos.flush(5)
    until(lambda: worker.photos.idle)
    assert worker.power_off["state"] == "recording"


def test_stopping_the_service_saves_what_is_waiting(worker, card):
    arm(worker)
    card.stalls = [1.0]
    for index in range(1, 4):
        worker._handle_photos(at(index))
    worker.stop()
    check_positions(worker.session.directory, [1, 2, 3])


def test_the_service_stops_when_told_to(worker, monkeypatch):
    """It used to wait for ever on its own event loop to withdraw its announcement."""
    import uvicorn

    monkeypatch.setattr(_svc, "worker", worker)
    monkeypatch.setattr(_svc, "_network_addresses", lambda: ["127.0.0.1"])
    monkeypatch.setattr(worker, "start", lambda: None)
    server = uvicorn.Server(uvicorn.Config(_svc.app, host="127.0.0.1", port=0, log_level="error"))
    thread = threading.Thread(target=server.run, daemon=True)
    thread.start()
    until(lambda: server.started and _svc._mdns_info is not None, 10)
    server.should_exit = True
    thread.join(8)
    assert not thread.is_alive()


# -- exposure ------------------------------------------------------------------


def agc():
    return {"exposure_modes": {"normal": {"shutter": [100, 66666], "gain": [1.0, 16.0]}}}


@pytest.mark.parametrize("tuning", [
    {"algorithms": [{"rpi.black_level": {}}, {"rpi.agc": agc()}]},
    {"algorithms": [{"rpi.agc": {"channels": [agc(), agc()]}}]},
])
def test_the_shutter_and_gain_limits_reach_the_camera(tuning):
    limit_exposure(tuning)
    found = next(a["rpi.agc"] for a in tuning["algorithms"] if "rpi.agc" in a)
    for channel in found.get("channels", [found]):
        mode = channel["exposure_modes"]["normal"]
        assert max(mode["shutter"]) == 1000  # 1/1000 s
        assert max(mode["gain"]) == HIGHEST_GAIN
        assert min(mode["shutter"]) < 500 and mode["gain"][0] == 1.0  # faster in bright sun


def test_a_tuning_that_cannot_be_limited_is_refused():
    with pytest.raises(RuntimeError):
        limit_exposure({"algorithms": [{"rpi.awb": {}}]})


class Library:
    """Like picamera2: settings are read once, when it first looks for cameras."""

    def __init__(self, model):
        self.model, self.settings, self.opened = model, None, []

    def load_tuning_file(self, name):
        return {"name": name, "algorithms": [{"rpi.agc": agc()}]}

    def global_camera_info(self):
        self.settings = self.settings or "none"
        return [{"Model": self.model}]

    def __call__(self, tuning=None):
        if self.model is None:
            raise IndexError("list index out of range")
        self.settings = self.settings or tuning["name"]
        self.opened.append(self.settings)
        return SimpleNamespace(camera_properties={"Model": self.model}, close=self.close)

    def close(self):
        self.settings = None


@pytest.mark.parametrize("model", ["imx708", "imx708_wide"])
def test_the_limits_are_in_place_before_the_camera_is_asked_anything(monkeypatch, model):
    library = Library(model)
    monkeypatch.setitem(sys.modules, "picamera2", SimpleNamespace(Picamera2=library))
    _, found = PiCameraModule3._open()
    assert found == model and library.opened[-1] == f"{model}.json"


def test_a_missing_camera_says_what_to_check(monkeypatch):
    monkeypatch.setitem(sys.modules, "picamera2", SimpleNamespace(Picamera2=Library(None)))
    with pytest.raises(RuntimeError, match="ribbon cable"):
        PiCameraModule3._open()


@pytest.mark.parametrize("shutter, gain", [(66645, 5.8), (1000, 16.0)])
def test_ignored_limits_are_refused(shutter, gain):
    PiCameraModule3._check_limits({"ExposureTime": 999, "AnalogueGain": 8.0})
    with pytest.raises(RuntimeError, match="ignored the exposure limits"):
        PiCameraModule3._check_limits({"ExposureTime": shutter, "AnalogueGain": gain})


def test_exposure_steps_only_ever_go_up():
    assert EXPOSURE_STEPS["shutter"] == sorted(EXPOSURE_STEPS["shutter"])
    assert EXPOSURE_STEPS["gain"] == sorted(EXPOSURE_STEPS["gain"])


def test_the_pi_camera_reports_the_settings_of_the_same_picture():
    np = pytest.importorskip("numpy")
    released = []
    small = np.full((1080, 1280), 90, np.uint8)
    small[720:] = 255  # colour, which is not brightness
    small[:72] = 252  # a tenth of the picture is white

    camera = PiCameraModule3.__new__(PiCameraModule3)
    camera.lens = "wide"
    camera._camera = SimpleNamespace(capture_request=lambda: SimpleNamespace(
        save=lambda name, stream, format: stream.write(b"\xff\xd8photo"),
        get_metadata=lambda: {"ExposureTime": 800, "AnalogueGain": 3.5},
        make_array=lambda name: small,
        release=lambda: released.append(1),
    ))
    photo = camera.capture()
    assert (photo.exposure_s, photo.gain, photo.lens) == (0.0008, 3.5, "wide")
    assert photo.white == pytest.approx(0.1) and photo.brightness == pytest.approx(106.2)
    assert released == [1]


# -- warnings about bad photos ---------------------------------------------------


@pytest.mark.parametrize("change, found", [
    ({}, []), ({"brightness": 30.0}, ["dark"]), ({"brightness": 230.0}, ["bright"]),
    ({"white": 0.2}, ["bright"]), ({"exposure_s": 1 / 300}, ["blurry"]),
    ({"brightness": None, "white": None, "exposure_s": None}, []),
])
def test_photo_problems(change, found):
    assert problems(replace(GOOD, **change), PLAN) == found


def test_blur_uses_the_planned_speed_and_height_and_the_right_lens():
    slow = replace(GOOD, exposure_s=1 / 1000)
    assert blur_px(slow, PLAN) == pytest.approx(0.42, abs=0.01)
    assert blur_px(replace(slow, lens="wide"), PLAN) < blur_px(slow, PLAN)
    assert problems(slow, {**PLAN, "ground_speed_ms": 15.0}) == ["blurry"]
    assert blur_px(slow, None) is None


def test_one_bad_photo_is_not_a_warning_but_three_are():
    log = QualityLog()
    for found in ([], ["dark"], [], ["dark"]):
        log.add(found)
    assert log.warnings() == []
    log.add(["dark"])
    assert log.warnings() == [
        {"kind": "dark", "recent": 3, "recent_of": 5, "total": 3, "checked": 5}]
    for _ in range(40):
        log.add([])
    assert log.warnings() == []  # 3 of 45, all long ago


def test_exposure_is_recorded_and_bad_photos_reach_the_page(worker):
    worker.survey_plan = {**PLAN, "ground_speed_ms": 30.0}
    arm(worker)
    feed(worker, *(at(n) for n in range(1, 4)))
    record = log_of(worker.session.directory)[0]
    assert (record["exposure_s"], record["gain"], record["brightness"]) == (0.0005, 1.0, 110.0)
    assert record["problems"] == ["blurry"] and record["blur_px"] > 1
    warning, = _svc._session_summary(worker.session)["quality"]
    assert (warning["kind"], warning["total"]) == ("blurry", 3)


def test_the_wide_camera_fails_preflight(worker, monkeypatch):
    class PiCamera(FakeCamera):
        lens = "wide"

    monkeypatch.setattr(_svc, "worker", _svc.CaptureWorker(PiCamera()))
    ok, detail, _ = _svc._test_camera(False)
    assert not ok and "wide" in detail
