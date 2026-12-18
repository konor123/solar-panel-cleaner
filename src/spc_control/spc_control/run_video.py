"""Save each trial camera's native MJPEG stream alongside its telemetry."""

from __future__ import annotations

import json
import shutil
import subprocess
import threading
import time
from pathlib import Path
from typing import Callable, Iterator

_SOI = b"\xff\xd8"
_EOI = b"\xff\xd9"
_MAX_FRAME_BUFFER_BYTES = 4_000_000


def iter_mjpeg_frames(stream) -> Iterator[bytes]:
    """Yield complete JPEG payloads from a byte stream delimited by SOI/EOI markers."""
    read_fn = getattr(stream, "read1", stream.read)
    buf = bytearray()
    while True:
        try:
            chunk = read_fn(65536)
        except (OSError, ValueError):
            break
        if not chunk:
            break
        buf.extend(chunk)
        while True:
            soi = buf.find(_SOI)
            if soi == -1:
                if len(buf) > 1:
                    del buf[:-1]
                break
            if soi > 0:
                del buf[:soi]
            eoi = buf.find(_EOI, 2)
            if eoi == -1:
                if len(buf) > _MAX_FRAME_BUFFER_BYTES:
                    nxt = buf.find(_SOI, 2)
                    if nxt != -1:
                        del buf[:nxt]
                    else:
                        buf.clear()
                break
            end = eoi + 2
            yield bytes(buf[:end])
            del buf[:end]


class RunVideo:
    def __init__(
        self,
        directory: Path,
        run_id: str,
        epoch: float,
        *,
        frame_callback: Callable[[str, bytes, float], None] | None = None,
    ):
        self.directory = directory
        self.run_id = run_id
        self.epoch = epoch
        self.frame_callback = frame_callback
        self.started = time.monotonic()
        self.processes: dict[str, subprocess.Popen] = {}
        self.results: dict[str, dict] = {}
        self._reader_threads: dict[str, threading.Thread] = {}

    def _ready(self, side: str) -> bool:
        if self.processes[side].poll() is not None:
            return True
        try:
            return Path(self.results[side]["path"]).stat().st_size > 4096
        except FileNotFoundError:
            return False

    def _pipe_reader(self, side: str, stream) -> None:
        cb = self.frame_callback
        if cb is None:
            return
        for frame in iter_mjpeg_frames(stream):
            try:
                cb(side, frame, time.monotonic())
            except Exception:
                pass

    def __enter__(self):
        try:
            for side, model in (("front", "RYS"), ("rear", "DECXIN")):
                path = self.directory / f"vertical_{self.run_id}_{side}.mkv"
                try:
                    devices = list(Path("/dev/v4l/by-id").glob(f"usb-{model}*-video-index0"))
                    if len(devices) != 1:
                        raise OSError(f"expected one {model} camera, found {len(devices)}")
                    if path.exists():
                        raise FileExistsError(path)
                    # Split available space between cameras and reserve room for telemetry.
                    limit = (shutil.disk_usage(self.directory).free - 256 * 1024**2) // 2
                    if limit < 1024**2:
                        raise OSError("insufficient space for video")
                    cmd = [
                        "ffmpeg", "-hide_banner", "-loglevel", "error", "-n",
                        "-f", "v4l2", "-input_format", "mjpeg", "-video_size", "1280x720",
                        "-framerate", "15", "-timestamps", "abs",
                        "-probesize", "32", "-i", str(devices[0]),
                    ]
                    if self.frame_callback is not None:
                        cmd += ["-map", "0:v"]
                    cmd += [
                        "-c:v", "copy",
                        "-copyts", "-output_ts_offset", f"{-self.epoch:.6f}",
                        "-cluster_time_limit", "1000", "-flush_packets", "1",
                        "-fs", str(limit), str(path),
                    ]
                    if self.frame_callback is not None:
                        cmd += ["-map", "0:v", "-c:v", "copy", "-f", "mjpeg", "pipe:1"]
                        stdout_target = subprocess.PIPE
                    else:
                        stdout_target = subprocess.DEVNULL
                    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=stdout_target)
                    self.processes[side] = proc
                    self.results[side] = {"path": str(path)}
                    if self.frame_callback is not None and proc.stdout is not None:
                        th = threading.Thread(
                            target=self._pipe_reader,
                            args=(side, proc.stdout),
                            name=f"spc-video-{side}",
                            daemon=True,
                        )
                        th.start()
                        self._reader_threads[side] = th
                except OSError as exc:
                    self.results[side] = {"status": "failed", "error": str(exc)}
                    print(f"VIDEO {side}: {exc}", flush=True)

            # Give both inputs time to deliver their first packet before enabling drive.
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                if all(self._ready(side) for side in self.processes):
                    break
                time.sleep(0.05)
            return self
        except BaseException:
            self.close()
            raise

    def close(self):
        stop_s = time.monotonic() - self.started
        for side, proc in self.processes.items():
            result = self.results[side]
            result["status"] = "partial"
            if proc.poll() is None:
                try:
                    proc.stdin.write(b"q\n")
                    proc.stdin.flush()
                    result["status"] = "recorded"
                except OSError:
                    pass
            try:
                proc.stdin.close()
            except OSError:
                pass

        for side, proc in self.processes.items():
            result = self.results[side]
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            if proc.stdout is not None:
                try:
                    proc.stdout.close()
                except OSError:
                    pass
            th = self._reader_threads.get(side)
            if th is not None and th.is_alive():
                th.join(timeout=1.5)
            if proc.returncode != 0:
                result["status"] = "partial"
            try:
                probe = subprocess.run([
                    "ffprobe", "-v", "error", "-select_streams", "v:0",
                    "-read_intervals", "%+#1", "-show_entries", "packet=pts_time:format=duration,size",
                    "-of", "json", result["path"],
                ], capture_output=True, check=True, timeout=3)
                info = json.loads(probe.stdout)
                result["first_frame_s"] = float(info["packets"][0]["pts_time"])
                result["bytes"] = int(info["format"]["size"])
                if "duration" in info["format"]:
                    result["end_s"] = float(info["format"]["duration"])
                if result.get("end_s", 0) < stop_s - 1.0:
                    result["status"] = "partial"
            except (OSError, ValueError, IndexError, KeyError, subprocess.SubprocessError) as exc:
                result.update(status="failed", error=str(exc))
            print(f"VIDEO {side}: {json.dumps(result)}", flush=True)

    def __exit__(self, *_):
        self.close()
