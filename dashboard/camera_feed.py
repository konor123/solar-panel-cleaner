"""Dashboard camera transport for Wi-Fi and USB."""

import base64
import binascii
import http.client
import ipaddress
import json
import math
import subprocess
import threading
import time
from concurrent.futures import Future, TimeoutError
from dataclasses import dataclass

import robot


@dataclass(frozen=True)
class Frame:
    data: bytes
    via: str
    started: float
    hint: str = ""


class Unchanged:
    pass


class Freshness:
    """The status API describes a nearby sample, not the JPEG itself."""

    def __init__(self):
        self.last = -1e9
        self.analysis = None
        self.accepted = -1e9

    def check(self, info, now):
        if info.get("image_available") is False:
            return None
        age = info.get("image_age_sec")
        if not isinstance(age, (float, int)) or not math.isfinite(age):
            return (None, None, "")
        if not 0 <= age < 1.8:
            return None
        src = info.get("image_source")
        number = info.get("frame_id") if src == "annotated" else None
        if type(number) != int:
            number = None
        stamp = now - age
        if stamp < self.last - 0.04:
            return None
        if number is not None and self.analysis is not None and number <= self.analysis:
            if number == self.analysis or now - self.accepted < 4:
                return None
        return (stamp, number, src if src in ("raw", "annotated") else "")

    def commit(self, candidate, now):
        stamp, number, _ = candidate
        if stamp is not None:
            self.last = max(stamp, self.last)
        if number is not None:
            self.analysis = number
            self.accepted = now


_clocks = {}


def _metadata(target, side):
    try:
        if target == "USB":
            raw = subprocess.check_output(
                [
                    str(robot.ADB),
                    "-s",
                    robot.SERIAL,
                    "shell",
                    'curl -q -fsS -m 0.6 --noproxy "*" http://127.0.0.1:8090/api/v1/vision/dirt/status',
                ],
                timeout=0.85,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
                stderr=subprocess.DEVNULL,
            )
        else:
            c = http.client.HTTPConnection(target, 8090, timeout=0.55)
            try:
                c.request("GET", "/api/v1/vision/dirt/status")
                r = c.getresponse()
                if r.status != 200:
                    return {}
                raw = r.read(65536)
            finally:
                c.close()
        info = json.loads(raw)["cameras"][side]
        return info if isinstance(info, dict) else {}
    except (KeyError, TypeError, ValueError, OSError, http.client.HTTPException, subprocess.SubprocessError):
        return {}


_guard = threading.Lock()
_pending = {}
_last = {}
_limit = 1500000
_verified = None


def fallback_target():
    """Verify only the configured robot, independently of control status."""
    global _verified
    now = time.monotonic()
    if _verified and now < _verified[0]:
        return _verified[1]
    target = None
    try:
        address = ipaddress.IPv4Address((robot.ROOT / "robot_ip.txt").read_text().strip())
        if address.is_private and not address.is_loopback and not address.is_link_local:
            robot.status(str(address))
            target = str(address)
    except (KeyError, TypeError, ValueError, OSError, http.client.HTTPException):
        pass
    if not target:
        try:
            if (
                subprocess.check_output(
                    [str(robot.ADB), "-s", robot.SERIAL, "get-state"],
                    timeout=0.4,
                    creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
                    stderr=subprocess.DEVNULL,
                ).strip()
                == b"device"
            ):
                target = "USB"
        except (OSError, subprocess.SubprocessError):
            pass
    _verified = (now + (6 if target else 1), target)
    return target


def _usb(side, port=robot.PORT, route="preview"):
    # The older board shell can translate LF, so never pass raw binary via a PTY.
    cmd = f'curl -q -fsS -m 1 --max-filesize {_limit} --noproxy "*" http://127.0.0.1:{port}/api/v1/{route}/{side}.jpg | base64'
    raw = subprocess.check_output(
        [str(robot.ADB), "-s", robot.SERIAL, "shell", cmd],
        timeout=1.4,
        creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        stderr=subprocess.DEVNULL,
    )
    return base64.b64decode(b"".join(raw.split()), validate=True)


def _wifi(target, side, start, port=8090, route="camera"):
    left = 1.9 - (time.monotonic() - start)
    if left <= 0:
        return None
    conn = http.client.HTTPConnection(target, port, timeout=left)
    try:
        conn.request("GET", f"/api/v1/{route}/{side}.jpg", headers={"Cache-Control": "no-cache"})
        sock = conn.sock
        r = conn.getresponse()
        if r.status != 200 or r.getheader("Content-Type", "").split(";")[0] != "image/jpeg":
            return None
        size = int(r.getheader("Content-Length", "0"))
        if not 0 < size <= _limit:
            return None
        data = bytearray()
        while len(data) < size:
            left = 1.9 - (time.monotonic() - start)
            if left <= 0:
                return None
            sock.settimeout(left)
            chunk = r.read1(min(65536, size - len(data)))
            if not chunk:
                return None
            data.extend(chunk)
        return bytes(data)
    finally:
        conn.close()


def _valid(data):
    return data and len(data) <= _limit and data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9")


def _fetch(target, side):
    start = time.monotonic()
    via = "USB" if target == "USB" else "Wi-Fi"

    def read(port, route):
        try:
            if target == "USB":
                return _usb(side) if route == "preview" else _usb(side, port, route)
            return _wifi(target, side, start, port, route)
        except (ValueError, OSError, http.client.HTTPException, subprocess.SubprocessError, binascii.Error):
            return None

    data = read(robot.PORT, "preview")
    if _valid(data):
        if time.monotonic() - start >= 1.5:
            return Unchanged()
        return Frame(data, via, start, "preview")

    # Older installations expose only the vendor JPEG and separate status.
    clock = _clocks.setdefault((target, side), Freshness())
    before = time.monotonic()
    info = _metadata(target, side)
    candidate = clock.check(info, (before + time.monotonic()) / 2)
    if candidate is None:
        return Unchanged()
    stamp, _, source = candidate
    origin = min(start, stamp) if stamp is not None else start
    if time.monotonic() - origin >= 1.0:
        return Unchanged()
    data = read(8090, "camera")
    if not _valid(data):
        return None
    now = time.monotonic()
    if now - origin >= 1.98:
        return Unchanged()
    clock.commit(candidate, now)
    return Frame(data, via, origin, source)


def camera(target, side):
    if side not in ("front", "rear"):
        return None
    key = (target, side)
    with _guard:
        recent = _last.get(key)
        if recent and time.monotonic() - recent.started < 0.125:
            return recent
        request = _pending.get(key)
        owner = request is None
        if owner:
            request = Future()
            _pending[key] = request
    if not owner:
        try:
            return request.result(timeout=1.95)
        except TimeoutError:
            return None
    frame = None
    try:
        frame = _fetch(target, side)
        return frame
    finally:
        with _guard:
            if isinstance(frame, Frame):
                _last[key] = frame
            _pending.pop(key, None)
            request.set_result(frame)
