"""A slow log must not take ownership of the manager's shutdown thread."""
import ast
import io
from pathlib import Path
import sys
import threading
from types import SimpleNamespace

import pytest

from mongla_manager import srot_recorder as R


def _message(value):
    return SimpleNamespace(get_msgbuf=lambda: bytes([value]))


class _BlockedRaw(io.RawIOBase):
    def __init__(self):
        super().__init__()
        self.entered = threading.Event()
        self.release = threading.Event()
        self.data = bytearray()

    def writable(self):
        return True

    def write(self, data):
        self.entered.set()
        if not self.release.wait(5):
            raise TimeoutError('test did not release the raw write')
        self.data.extend(data)
        return len(data)


def _expire_grace(recorder, monkeypatch):
    """Expire only the wait budget; the actual I/O and owner keep running.

    The join seam also permits the regression to run against the old code.
    No wall-clock three-second sleep is needed to force a timed-out owner.
    """
    join = recorder._thread.join
    monkeypatch.setattr(recorder._thread, 'join', lambda timeout: join(0))
    closed = getattr(recorder, '_closed', None)
    if closed is not None:
        monkeypatch.setattr(closed, 'wait', lambda timeout: closed.is_set())
    return join


@pytest.mark.parametrize('queued', [0, 6])
def test_stop_returns_incomplete_without_waiting_on_file_io(monkeypatch, tmp_path, queued):
    raw = _BlockedRaw()
    sink = io.BufferedWriter(raw, buffer_size=8)
    monkeypatch.setattr(R, 'open', lambda *a, **k: sink, raising=False)
    errors = []
    log = SimpleNamespace(info=lambda *a: None, error=errors.append)
    recorder = R.SrotRecorder(tmp_path / 'blocked.tlog', queue_max=2, log=log)
    recorder.write(_message(1))
    recorder.start()
    assert raw.entered.wait(1)
    for number in range(queued):
        recorder.write(_message(number + 2))
    assert len(recorder._q) == min(queued, 2)
    assert recorder.dropped == max(queued - 2, 0)
    owner_join = _expire_grace(recorder, monkeypatch)
    returned = threading.Event()
    result = []

    def stop():
        try:
            result.append(recorder.stop())
        finally:
            returned.set()

    caller = threading.Thread(target=stop, daemon=True)
    caller.start()
    try:
        assert returned.wait(0.5), 'stop waited on file I/O after its grace expired'
        assert result == [False]
        assert recorder._thread.is_alive() and not sink.closed
        assert errors and 'incomplete' in errors[-1].lower()
        # The stop boundary ends admission, including during incomplete I/O.
        before = len(recorder._q), recorder.dropped
        recorder.write(_message(99))
        assert (len(recorder._q), recorder.dropped) == before
    finally:
        raw.release.set()
        caller.join(2)
        owner_join(2)
    assert not caller.is_alive() and not recorder._thread.is_alive()
    assert sink.closed and recorder._fh is None
    assert recorder.written == 1 + min(queued, 2)
    assert recorder.write_errors == 0


class _PauseAfterWrite:
    """Pause at a legal scheduling boundary, after the buffer releases its lock."""

    def __init__(self):
        self.raw = io.BytesIO()
        self.buffered = io.BufferedWriter(self.raw, buffer_size=8)
        self.entered = threading.Event()
        self.release = threading.Event()
        self.closed_by = None
        self.closed_bytes = None

    def write(self, data):
        count = self.buffered.write(data)
        if threading.current_thread().name == 'srot_recorder' and not self.entered.is_set():
            self.entered.set()
            if not self.release.wait(5):
                raise TimeoutError('test did not resume the writer')
        return count

    def flush(self):
        self.buffered.flush()

    def close(self):
        self.closed_by = threading.current_thread().name
        self.buffered.flush()
        self.closed_bytes = self.raw.getvalue()
        self.buffered.close()


def test_only_the_writer_finalizes_its_inflight_and_queued_batches(monkeypatch, tmp_path):
    sink = _PauseAfterWrite()
    monkeypatch.setattr(R, 'open', lambda *a, **k: sink, raising=False)
    recorder = R.SrotRecorder(tmp_path / 'handoff.tlog')
    recorder.write(_message(1))
    recorder.start()
    assert sink.entered.wait(1)
    recorder.write(_message(2))
    owner_join = _expire_grace(recorder, monkeypatch)
    try:
        assert recorder.stop() is False
        assert sink.closed_by is None
        assert recorder._fh is sink and recorder._thread.is_alive()
    finally:
        sink.release.set()
        owner_join(2)
    assert not recorder._thread.is_alive()
    assert sink.closed_by == 'srot_recorder'
    assert len(sink.closed_bytes) == 18
    assert recorder.written == 2 and recorder.write_errors == 0
    assert recorder.stop() is True


@pytest.mark.parametrize('stopped', [False, True])
def test_start_cannot_replace_an_instances_owned_file(tmp_path, stopped):
    recorder = R.SrotRecorder(tmp_path / 'single-use.tlog').start()
    first_thread, first_file = recorder._thread, recorder._fh
    if stopped:
        recorder.stop()
    try:
        with pytest.raises(RuntimeError, match='single-use'):
            recorder.start()
    finally:
        # Cleanup also works on the failing-before code, which starts twice.
        recorder.stop()
        first_thread.join(2)
        recorder._thread.join(2)
        if not first_file.closed:
            first_file.close()


@pytest.mark.parametrize('completed', [False, True])
def test_emergency_cleanup_reports_incomplete_recording_and_continues(capsys, completed):
    # Execute the actual emergency function body without importing the ROS node.
    # No hardware methods run; these callbacks only record cleanup order.
    source = Path(R.__file__).with_name('auv_manager_node.py')
    tree = ast.parse(source.read_text())
    function = next(node for node in tree.body
                    if isinstance(node, ast.FunctionDef) and node.name == '_emergency_stop')
    module = ast.Module(body=[function], type_ignores=[])
    scope = {'sys': sys, '_KILL_BANNER': '', 'EMERGENCY_DISARM_S': 8.0}
    exec(compile(module, str(source), 'exec'), scope)
    calls = []
    node = SimpleNamespace(
        mongla=SimpleNamespace(request_abort=lambda: calls.append('abort')),
        fc=SimpleNamespace(stop_motion=lambda: calls.append('brake'),
                           send_neutral=lambda: calls.append('neutral'),
                           disarm=lambda **kw: (True, 'fixture')),
        _recorder=SimpleNamespace(stop=lambda: completed),
        yaw_source=SimpleNamespace(close=lambda: calls.append('yaw')),
        _vision_states={'front': SimpleNamespace(close=lambda: calls.append('vision'))})
    scope['_emergency_stop'](node)
    line = next(line for line in capsys.readouterr().err.splitlines()
                if 'close replay log' in line)
    assert ('[OK]' if completed else '[--]') in line
    assert calls == ['abort', 'brake', 'neutral', 'yaw', 'vision']
