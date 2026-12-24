"""Offload transfer logic.

The interesting behaviour is what happens when a transfer is interrupted, so
these drive the client with a stubbed network layer rather than a real server:
partial files, repeated failures, and wrong sizes are all easy to arrange and
awkward to provoke against a live service.
"""

from __future__ import annotations

import hashlib

import pytest

from gcs.offload import DEFAULT_CANDIDATES, CompanionClient, CompanionError, OffloadResult, PhotoTransfer


class StubClient(CompanionClient):
    """A client whose downloads are scripted instead of networked."""

    def __init__(self, contents: dict[str, bytes], fail_times: int = 0, truncate_to: int | None = None):
        super().__init__("http://stub")
        self.contents = contents
        self.fail_times = fail_times
        self.truncate_to = truncate_to
        self.requests: list[tuple[str, int]] = []
        self.retry_wait_s = 0

    def log(self) -> bytes:
        """The Pi's photo log, listing every photo."""
        return b"".join(b'{"file": "%s"}\n' % name.encode() for name in self.contents)

    def _get_json(self, path):
        name, _, query = path.rsplit("/check", 1)[0].rsplit("/", 1)[-1], *path.partition("?first=")[1:]
        data = {"manifest": self.log(), **self.contents}.get(name)
        if data is None:
            error = CompanionError("not found")
            error.status = 404
            raise error
        start = data[:int(query)] if query else data
        return {"bytes": len(data), "sha256": hashlib.sha256(start).hexdigest()}

    def photos(self, session):
        return [{"name": n, "bytes": len(b)} for n, b in self.contents.items()]

    def _download_file(self, path, target, resume_from: int = 0) -> int:
        self.requests.append((path, resume_from))

        if self.fail_times > 0:
            self.fail_times -= 1
            raise CompanionError("simulated network failure")

        name = path.rsplit("/", 1)[-1]
        if name == "manifest":
            target.write_bytes(self.log())
            return len(self.log())
        data = self.contents.get(name)
        if data is None:
            raise CompanionError("not found")

        if self.truncate_to is not None:
            data = data[: self.truncate_to]

        chunk = data[resume_from:]
        target.parent.mkdir(parents=True, exist_ok=True)
        with target.open("ab" if resume_from else "wb") as handle:
            handle.write(chunk)
        return len(chunk)


PHOTOS = {"IMG_0001.jpg": b"a" * 1000, "IMG_0002.jpg": b"b" * 2000}


class TestFreshDownload:
    def test_downloads_everything(self, tmp_path):
        client = StubClient(dict(PHOTOS))
        result = client.download_session("flight", tmp_path)

        assert result.complete
        assert result.downloaded == 2
        assert result.skipped == 0
        assert result.bytes_transferred == 3000

    def test_writes_files_with_correct_contents(self, tmp_path):
        StubClient(dict(PHOTOS)).download_session("flight", tmp_path)
        images = tmp_path / "flight" / "images"
        assert (images / "IMG_0001.jpg").read_bytes() == b"a" * 1000
        assert (images / "IMG_0002.jpg").read_bytes() == b"b" * 2000


class TestSkipAndResume:
    def test_complete_files_are_skipped(self, tmp_path):
        client = StubClient(dict(PHOTOS))
        client.download_session("flight", tmp_path)

        again = StubClient(dict(PHOTOS))
        result = again.download_session("flight", tmp_path)

        assert result.skipped == 2
        assert result.downloaded == 0
        assert result.bytes_transferred == 0
        # No photo requests at all, only the manifest attempt.
        assert not [r for r in again.requests if "photos" in r[0]]

    def test_partial_file_resumes_from_where_it_stopped(self, tmp_path):
        images = tmp_path / "flight" / "images"
        images.mkdir(parents=True)
        (images / "IMG_0001.jpg").write_bytes(b"a" * 400)

        client = StubClient(dict(PHOTOS))
        result = client.download_session("flight", tmp_path)

        transfer = next(t for t in result.transfers if t.name == "IMG_0001.jpg")
        assert transfer.resumed
        assert transfer.transferred_bytes == 600  # only the missing tail
        assert (images / "IMG_0001.jpg").read_bytes() == b"a" * 1000

    @pytest.mark.parametrize("local", [b"x" * 5000, b"x" * 1000, b"x" * 400])
    def test_a_damaged_local_file_is_replaced(self, tmp_path, local):
        """Even one of exactly the right size."""
        images = tmp_path / "flight" / "images"
        images.mkdir(parents=True)
        (images.parent / "captures.jsonl").write_bytes(StubClient(PHOTOS).log())  # so it is the same flight
        (images / "IMG_0001.jpg").write_bytes(local)

        client = StubClient(dict(PHOTOS))
        result = client.download_session("flight", tmp_path)

        assert result.complete
        assert (images / "IMG_0001.jpg").read_bytes() == b"a" * 1000

    def test_a_second_run_repairs_a_partial_first_run(self, tmp_path):
        broken = StubClient(dict(PHOTOS), truncate_to=300)
        first = broken.download_session("flight", tmp_path)
        assert not first.complete

        good = StubClient(dict(PHOTOS))
        second = good.download_session("flight", tmp_path)
        assert second.complete


class TestFailureHandling:
    def test_transient_failures_are_retried(self, tmp_path):
        client = StubClient(dict(PHOTOS), fail_times=2)
        result = client.download_session("flight", tmp_path, attempts=4)
        assert result.complete

    def test_persistent_failure_is_reported_not_hidden(self, tmp_path):
        client = StubClient(dict(PHOTOS), fail_times=99)
        result = client.download_session("flight", tmp_path, attempts=2)

        assert not result.complete
        assert len(result.failed) == 2
        assert "simulated network failure" in result.failed[0].error

    def test_size_mismatch_is_caught(self, tmp_path):
        """A truncated transfer must not be reported as success."""
        client = StubClient(dict(PHOTOS), truncate_to=100)
        result = client.download_session("flight", tmp_path, attempts=1)

        assert not result.complete
        assert "only 100 of 1000 bytes" in result.failed[0].error

    def test_exit_status_reflects_failure(self, tmp_path):
        client = StubClient(dict(PHOTOS), fail_times=99)
        result = client.download_session("flight", tmp_path, attempts=1)
        assert result.failed and not result.complete


class LogFails(StubClient):
    """Photos arrive, the photo log never does."""

    def _download_file(self, path, target, resume_from: int = 0) -> int:
        if path.endswith("/manifest"):
            raise CompanionError("connection reset")
        return super()._download_file(path, target, resume_from)


class TestPhotoLog:
    def test_a_log_that_never_arrives_is_reported(self, tmp_path):
        result = LogFails(dict(PHOTOS)).download_session("flight", tmp_path)
        assert result.downloaded == 2 and not result.failed
        assert not result.complete
        assert "photo log FAILED" in result.summary()


def listing(name, flight=None, part=1, photos=3, log=True, active=False):
    return {"name": name, "flight": flight or name, "part": part, "photos": photos,
            "log": log, "active": active}


class TestFindFlight:
    """The Pi lists flights newest first, by its own count."""

    def find(self, monkeypatch, name, *sessions):
        client = StubClient({})
        monkeypatch.setattr(client, "sessions", lambda: list(sessions))
        return client.find_flight(name)

    def test_a_split_flight_is_found_whole_from_any_folder(self, monkeypatch):
        all_of_them = [listing("c", "a", 2), listing("b"), listing("a", "a", 1)]
        for name, parts in (("c", ["a", "c"]), ("a", ["a", "c"]), ("b", ["b"]),
                            ("", ["a", "c"]), ("  ", ["a", "c"])):
            assert self.find(monkeypatch, name, *all_of_them) == parts

    def test_blank_skips_folders_where_nothing_was_triggered(self, monkeypatch):
        empty = listing("armed-only", photos=0, log=False)
        assert self.find(monkeypatch, "", empty, listing("flight")) == ["flight"]

    def test_blank_does_not_skip_a_flight_that_lost_every_photo(self, monkeypatch):
        assert self.find(monkeypatch, "", listing("bad", photos=0), listing("old")) == ["bad"]

    @pytest.mark.parametrize("name, sessions, why", [
        ("nope", [listing("a")], "no flight called"),
        ("", [], "no photos"),
        ("", [listing("now", active=True), listing("a")], "still being recorded"),
        ("a", [listing("b", "a", 2, active=True), listing("a")], "still being recorded"),
    ])
    def test_it_says_why_not(self, monkeypatch, name, sessions, why):
        with pytest.raises(CompanionError, match=why):
            self.find(monkeypatch, name, *sessions)


class TestSummary:
    def test_summary_counts_each_category(self):
        result = OffloadResult(session="f", destination=".")
        result.transfers = [
            PhotoTransfer("a", 10, transferred_bytes=10),
            PhotoTransfer("b", 10, skipped=True),
            PhotoTransfer("c", 10, error="boom"),
        ]
        summary = result.summary()
        assert "1 downloaded" in summary
        assert "1 already present" in summary
        assert "1 FAILED" in summary

    def test_clean_run_does_not_mention_failures(self):
        result = OffloadResult(session="f", destination=".")
        result.transfers = [PhotoTransfer("a", 10, transferred_bytes=10)]
        assert "FAILED" not in result.summary()


class TestDiscovery:
    def test_returns_none_when_nothing_answers(self):
        assert CompanionClient.discover(candidates=("http://127.0.0.1:1",), timeout=0.2) is None


def test_empty_photo_is_reported_as_failed(tmp_path):
    """A power cut can leave a zero-byte file; matching sizes must not hide it."""
    client = StubClient({**PHOTOS, "IMG_0003.jpg": b""})
    result = client.download_session("flight", tmp_path)
    assert not result.complete
    assert [t.name for t in result.failed] == ["IMG_0003.jpg"]
    assert result.downloaded == 2


class TestMissionUpload:
    def send(self, monkeypatch, reply):
        import json

        client = CompanionClient("http://stub")
        sent = []
        monkeypatch.setattr(
            client, "_read_json", lambda r: (sent.append(json.loads(r.data)), reply)[1])
        client.upload_mission([[1, 2]], 40, 12, ground_speed_ms=6.5)
        return sent[0]

    def test_the_speed_is_sent(self, monkeypatch):
        assert self.send(monkeypatch, {"ground_speed_ms": 6.5})["ground_speed_ms"] == 6.5

    @pytest.mark.parametrize("reply", [{"verified": True}, {"ground_speed_ms": 8.0}])
    def test_a_pi_that_ignores_the_speed_is_not_a_success(self, monkeypatch, reply):
        with pytest.raises(CompanionError, match="out of date"):
            self.send(monkeypatch, reply)


def test_a_discovered_companion_gets_the_normal_time_limit(monkeypatch):
    """The short limit for finding it is too short for an upload."""
    monkeypatch.setattr(CompanionClient, "_discover_mdns", classmethod(lambda cls, **k: None))
    monkeypatch.setattr(CompanionClient, "health", lambda self: {})
    assert CompanionClient.discover(("http://stub",)).timeout == CompanionClient("x").timeout


def test_preflight_sends_the_plan(monkeypatch):
    import json

    client, sent = CompanionClient("http://stub"), []
    monkeypatch.setattr(
        CompanionClient, "_read_json", lambda self, r: sent.append(json.loads(r.data)) or {})
    client.preflight({"altitude_m": 40}, 60)
    assert sent == [{"plan": {"altitude_m": 40}, "estimated_photos": 60}]


def test_the_pi_is_looked_for_on_its_own_hotspot(monkeypatch):
    assert "10.42.0.1" in DEFAULT_CANDIDATES[0]  # first: each other one costs 2 s
    monkeypatch.setattr(CompanionClient, "_discover_mdns", classmethod(lambda cls, **k: None))

    def health(self):
        if "10.42.0.1" not in self.base_url:
            raise CompanionError("nothing there")

    monkeypatch.setattr(CompanionClient, "health", health)
    assert CompanionClient.discover().base_url == "http://10.42.0.1:8001"


@pytest.mark.parametrize("body, expected", [
    (b'{"detail": "2 waypoints fall outside the boundary"}', "2 waypoints fall outside"),
    (b'{"detail": [{"msg": "bad field"}]}', "422"),
    (b"<html>", "422"),
])
def test_a_refusal_says_why(monkeypatch, body, expected):
    import io
    import urllib.error
    import urllib.request

    def refuse(request, timeout):
        raise urllib.error.HTTPError(request.full_url, 422, "Unprocessable", {}, io.BytesIO(body))

    monkeypatch.setattr(urllib.request, "urlopen", refuse)
    with pytest.raises(CompanionError, match=expected):
        CompanionClient("http://stub").health()
