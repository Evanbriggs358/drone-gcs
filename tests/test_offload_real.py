"""Downloads from the real Pi service over a real connection that keeps breaking."""

from __future__ import annotations

import importlib
import os
import threading
import time

import pytest
import uvicorn

from gcs.companion.sessions import SessionInfo
from gcs.offload import CompanionClient, CompanionError

_svc = importlib.import_module("gcs.companion.service")


def flight(root, name, number, photos=3, seed=b"", closed=True):
    folder = root / name
    (folder / "images").mkdir(parents=True)
    SessionInfo(number=number, flight=name, armed=True, closed=closed).save(folder)
    for n in range(1, photos + 1):
        body = seed + bytes([n]) + os.urandom(300_000)
        (folder / "images" / f"IMG_{n:04d}.jpg").write_bytes(body)
    log = b"".join(b'{"file": "IMG_%04d.jpg"}\n' % n for n in range(1, photos + 1))
    log += b"".join(b'{"seq": %d, "id": "%s"}\n' % (n, os.urandom(8).hex().encode())
                    for n in range(4000))
    (folder / "captures.jsonl").write_bytes(log)
    (folder / "plan.json").write_bytes(b'{"altitude_m": 40}')
    return folder


def contents(folder):
    return {p.name: p.read_bytes() for p in folder.rglob("*")
            if p.is_file() and p.name != "session.json"}


@pytest.fixture()
def pi(tmp_path, monkeypatch):
    """The service, and a switch that cuts a file off part of the way through."""
    root = tmp_path / "pi"
    root.mkdir()
    monkeypatch.setattr(_svc, "PHOTO_ROOT", root)
    monkeypatch.setattr(_svc, "worker", _svc.CaptureWorker(_svc.open_camera(fake=True)))
    cut = {"files": 0, "seen": []}

    async def app(scope, receive, send):
        if scope["type"] != "http" or scope["path"].endswith("/check"):
            return await _svc.app(scope, receive, send)
        is_file = "/images" in scope["path"] or scope["path"].rsplit("/", 1)[-1] in (
            "manifest", "plan") or scope["path"].endswith(".jpg")
        if is_file:
            asked = dict(scope["headers"]).get(b"range", b"").decode()
            cut["seen"].append((scope["path"].rsplit("/", 1)[-1], asked))

        async def limited(message):
            if is_file and cut["files"] and message["type"] == "http.response.body":
                cut["files"] -= 1
                body = message.get("body", b"")
                await send({**message, "body": body[: len(body) // 2], "more_body": True})
                raise ConnectionError("the WiFi dropped")
            await send(message)

        await _svc.app(scope, receive, limited)

    server = uvicorn.Server(uvicorn.Config(
        app, host="127.0.0.1", port=0, log_level="critical", lifespan="off"))
    thread = threading.Thread(target=server.run, daemon=True)
    thread.start()
    deadline = time.monotonic() + 10
    while not server.started and time.monotonic() < deadline:
        time.sleep(0.01)
    port = server.servers[0].sockets[0].getsockname()[1]
    client = CompanionClient(f"http://127.0.0.1:{port}", timeout=5)
    client.retry_wait_s = 0
    client.root, client.cut = root, cut
    yield client
    server.should_exit = True
    thread.join(5)


def test_every_file_arrives_whole_and_the_pi_keeps_its_copy(pi, tmp_path):
    source = flight(pi.root, "one", 1)
    before = contents(source)
    result = pi.download_session("one", tmp_path / "laptop")
    assert result.complete and "every file checked" in result.summary()
    assert contents(tmp_path / "laptop" / "one") == before == contents(source)


@pytest.mark.parametrize("cuts", [1, 2, 3])
def test_cut_off_downloads_carry_on_where_they_stopped(pi, tmp_path, cuts):
    source = flight(pi.root, "one", 1)
    pi.cut["files"] = cuts
    assert pi.download_session("one", tmp_path / "laptop").complete
    assert contents(tmp_path / "laptop" / "one") == contents(source)
    log = [asked for name, asked in pi.cut["seen"] if name == "manifest"]
    assert len(log) == cuts + 1 and all(a.startswith("bytes=") for a in log[1:])


def test_a_dropped_connection_is_picked_up_by_the_next_run(pi, tmp_path):
    source = flight(pi.root, "one", 1)
    pi.cut["files"] = 1
    first = pi.download_session("one", tmp_path / "laptop", attempts=1)
    assert not first.complete and "Offload again" in first.summary()
    folder = tmp_path / "laptop" / "one"
    assert not (folder / "captures.jsonl").exists()  # never a partial file by its real name
    assert (folder / "captures.jsonl.part").stat().st_size > 0
    second = pi.download_session("one", tmp_path / "laptop")
    assert second.complete and second.destination == folder
    assert contents(folder) == contents(source)


def test_losing_the_pi_stops_early_and_says_so(pi, tmp_path, monkeypatch):
    flight(pi.root, "one", 1, photos=30)
    real, calls = pi._get_json, []

    def get(path):
        if path.endswith("/check") and "photos" in path:
            calls.append(path)
            if len(calls) > 5:
                raise CompanionError("timed out")
        return real(path)

    monkeypatch.setattr(pi, "_get_json", get)
    result = pi.download_session("one", tmp_path / "laptop", attempts=2)
    assert result.downloaded == 5 and len(result.failed) == 25 and len(calls) == 7


def test_the_latest_flight_goes_by_count_not_by_the_clock(pi):
    flight(pi.root, "2026-12-20_100000", 1)
    flight(pi.root, "1970-01-01_000012", 2)  # the clock was wrong for the newer one
    assert pi.find_flight("") == ["1970-01-01_000012"]


def test_another_flight_with_the_same_name_is_kept_apart(pi, tmp_path):
    """The card was replaced, and the clock started from the same moment again."""
    laptop = tmp_path / "laptop"
    first = flight(pi.root, "1970-01-01_000012", 1)
    pi.download_session(first.name, laptop)
    kept = contents(laptop / first.name)
    first.rename(tmp_path / "old-card")
    second = flight(pi.root, first.name, 1)
    result = pi.download_session(first.name, laptop)
    assert result.complete and result.destination.name == "1970-01-01_000012-2"
    assert contents(laptop / first.name) == kept
    assert contents(result.destination) == contents(second)
    assert pi.download_session(first.name, laptop).skipped == 3  # found again next time


# -- a flight that is not all there --------------------------------------------


def split(root, parts, flight_name="one"):
    for part in parts:
        name = flight_name if part == 1 else f"{flight_name}-part{part}"
        folder = flight(root, name, part)
        SessionInfo(number=part, flight=flight_name, part=part, armed=True, closed=True).save(folder)


def run_tool(pi, tmp_path, name="one"):
    import subprocess
    import sys
    from pathlib import Path

    result = subprocess.run(
        [sys.executable, "tools/offload.py", name, "--url", pi.base_url,
         "--output", str(tmp_path / "laptop")],
        cwd=Path(__file__).resolve().parent.parent, capture_output=True, timeout=60)
    return result.returncode, (result.stdout + result.stderr).decode("utf-8", "replace")


def test_the_tool_fetches_every_part(pi, tmp_path):
    split(pi.root, [1, 2])
    code, said = run_tool(pi, tmp_path)
    assert code == 0 and "FAILED" not in said, said
    assert {p.name for p in (tmp_path / "laptop").iterdir()} == {"one", "one-part2"}


def test_the_tool_fails_if_a_part_is_missing(pi, tmp_path):
    split(pi.root, [1, 3])
    code, said = run_tool(pi, tmp_path)
    assert code == 1 and "part 2 of this flight is not on the Pi" in said
    assert "Do not clear" in said


@pytest.mark.parametrize("photos", [0, 3])
def test_the_tool_fails_if_the_log_is_missing(pi, tmp_path, photos):
    (flight(pi.root, "one", 1, photos=photos) / "captures.jsonl").unlink()
    code, said = run_tool(pi, tmp_path)
    assert code == 1 and "log" in said and "FAILED" in said


def test_photos_the_log_lists_but_the_pi_lost_are_reported(pi, tmp_path):
    folder = flight(pi.root, "one", 1)
    (folder / "captures.jsonl").write_text(
        "".join('{"file": "IMG_%04d.jpg"}\n' % n for n in range(1, 6)) + '{"file": null}\n{"fi')
    result = pi.download_flight("one", tmp_path / "laptop")
    assert not result.complete and "2 photos in the log are not on the Pi" in result.summary()


@pytest.mark.parametrize("log", ["", '{"file": "IMG_0001.jpg"}\n'], ids=["empty", "cut short"])
def test_a_log_that_was_cut_short_is_reported(pi, tmp_path, log):
    (flight(pi.root, "one", 1) / "captures.jsonl").write_text(log)
    code, said = run_tool(pi, tmp_path)
    assert code == 1 and "log is cut short" in said


def test_a_flight_whose_end_was_never_recorded_is_reported(pi, tmp_path):
    flight(pi.root, "one", 1, closed=False)
    code, said = run_tool(pi, tmp_path)
    assert code == 1 and "cut off" in said


def test_photos_the_camera_missed_are_counted(pi, tmp_path):
    folder = flight(pi.root, "one", 1)
    with (folder / "captures.jsonl").open("a") as log:
        log.write('{"file": null}\n' * 50)
    result = pi.download_flight("one", tmp_path / "laptop")
    assert result.complete and "missed 50 photos" in result.summary()


def test_a_newer_recording_with_nothing_in_it_is_mentioned(pi, tmp_path):
    flight(pi.root, "one", 1)
    (flight(pi.root, "two", 2, photos=0) / "captures.jsonl").unlink()
    assert "newest recording, two, has no photos" in pi.download_flight("", tmp_path).summary()
    assert "newest" not in pi.download_flight("one", tmp_path).summary()


def test_an_unknown_flight_fails(pi, tmp_path):
    flight(pi.root, "one", 1)
    code, said = run_tool(pi, tmp_path, "two")
    assert code != 0 and "no flight called" in said


def test_a_flight_still_being_recorded_is_refused(pi):
    worker = _svc.worker
    worker.begin_session("now", None, automatic=True, armed=True)
    worker.vehicle.armed = True
    with pytest.raises(CompanionError, match="still being recorded"):
        pi.find_flight("")
    worker.vehicle.armed = False
    worker.end_session(5)
    with pytest.raises(CompanionError, match="no photos"):
        pi.find_flight("")


def test_nothing_on_the_pi_can_be_deleted_or_changed_from_here():
    methods = {m for route in _svc.app.routes for m in getattr(route, "methods", ())}
    assert methods <= {"GET", "HEAD", "POST"}
