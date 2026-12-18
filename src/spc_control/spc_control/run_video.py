"""Save each trial camera's native MJPEG stream alongside its telemetry."""

from __future__ import annotations

import json
import shutil
import subprocess
import time
from pathlib import Path


class RunVideo:
    def __init__(self, directory: Path, run_id: str, epoch: float):
        self.directory = directory
        self.run_id = run_id
        self.epoch = epoch
        self.started = time.monotonic()
        self.processes: dict[str, subprocess.Popen] = {}
        self.results: dict[str, dict] = {}

    def _ready(self, side: str) -> bool:
        if self.processes[side].poll() is not None:
            return True
        try:
            return Path(self.results[side]["path"]).stat().st_size > 4096
        except FileNotFoundError:
            return False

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
                    proc = subprocess.Popen([
                        "ffmpeg", "-hide_banner", "-loglevel", "error", "-n",
                        "-f", "v4l2", "-input_format", "mjpeg", "-video_size", "1280x720",
                        "-framerate", "15", "-timestamps", "abs",
                        "-probesize", "32", "-i", str(devices[0]), "-c:v", "copy",
                        "-copyts", "-output_ts_offset", f"{-self.epoch:.6f}",
                        "-cluster_time_limit", "1000", "-flush_packets", "1",
                        "-fs", str(limit), str(path),
                    ], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL)
                    self.processes[side] = proc
                    self.results[side] = {"path": str(path)}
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
