"""Synthetic /proc contract tests for tools.stage0_audit.scan_processes."""

from pathlib import Path
from types import SimpleNamespace
import os
import stat

import pytest

from tools.stage0_audit import scan_processes

DEVICE = "/dev/imu760"
IMU_RDEV = os.makedev(240, 7)
OTHER_RDEV = os.makedev(240, 8)
SERVICES = {
    "sc-robot-core.service": {
        "MainPID": "100",
        "ControlGroup": "/system.slice/sc-robot-core.service",
    }
}


def _proc_root(tmp_path: Path) -> Path:
    proc = tmp_path / "proc"
    proc.mkdir()
    return proc


def _add_pid(
    proc: Path,
    pid: int,
    name: str,
    ppid: int,
    cgroup: str,
    fds: tuple[str, ...] = (),
) -> Path:
    pid_dir = proc / str(pid)
    pid_dir.mkdir()
    (pid_dir / "exe").symlink_to(f"/bin/{name}")
    (pid_dir / "status").write_text(
        f"Name:\t{name}\nPPid:\t{ppid}\n", encoding="utf-8"
    )
    (pid_dir / "cgroup").write_text(cgroup + "\n", encoding="utf-8")
    fd_dir = pid_dir / "fd"
    fd_dir.mkdir()
    for fd in fds:
        (fd_dir / fd).write_text("", encoding="utf-8")
    return pid_dir


def _mock_fd_stats(
    monkeypatch: pytest.MonkeyPatch,
    proc: Path,
    entries: dict[tuple[int, str], tuple[int, int]],
) -> None:
    real_stat = Path.stat

    def fake_stat(self: Path, *args: object, **kwargs: object) -> SimpleNamespace:
        if self.parent.name == "fd" and self.parent.parent.parent == proc:
            key = (int(self.parent.parent.name), self.name)
            mode, rdev = entries.get(key, (stat.S_IFREG | 0o600, 0))
            return SimpleNamespace(st_mode=mode, st_rdev=rdev)
        return real_stat(self, *args, **kwargs)

    monkeypatch.setattr(Path, "stat", fake_stat)


def test_main_pid_transitive_children_and_nested_cgroups(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    proc = _proc_root(tmp_path)
    _add_pid(proc, 100, "core", 1, "0::/system.slice/sc-robot-core.service", ("4",))
    _add_pid(proc, 101, "child", 100, "0::/user.slice/other.service")
    _add_pid(proc, 102, "grandchild", 101, "1:name=systemd:/user.slice/other.service")
    _add_pid(
        proc,
        200,
        "nested",
        1,
        "0::/system.slice/sc-robot-core.service/worker.scope",
    )
    _add_pid(
        proc,
        201,
        "nested-v1",
        1,
        "1:name=systemd:/system.slice/sc-robot-core.service/worker.scope",
    )
    _mock_fd_stats(monkeypatch, proc, {})

    errors = []
    rows = scan_processes(proc, SERVICES, {DEVICE: IMU_RDEV}, errors)
    assert not errors
    assert {r["service"] for r in rows} == {"sc-robot-core.service"}

    assert {row["pid"] for row in rows} == {100, 101, 102, 200, 201}
    assert all(type(row["pid"]) is int for row in rows)


def test_device_holders_and_exclusions(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    proc = _proc_root(tmp_path)
    _add_pid(proc, 100, "core", 1, "0::/system.slice/sc-robot-core.service")
    _add_pid(proc, 300, "holder", 1, "0::/user.slice/other.service", ("3", "9"))
    _add_pid(proc, 400, "non-holder", 1, "0::/user.slice/other.service", ("3",))
    _add_pid(
        proc,
        500,
        "prefix",
        1,
        "0::/system.slice/sc-robot-core.service-helper",
        ("3",),
    )
    _add_pid(proc, 600, "regular", 1, "0::/user.slice/other.service", ("6",))
    _add_pid(proc, 700, "other-device", 1, "0::/user.slice/other.service", ("8",))
    _mock_fd_stats(
        monkeypatch,
        proc,
        {
            (300, "9"): (stat.S_IFCHR | 0o600, IMU_RDEV),
            (600, "6"): (stat.S_IFREG | 0o600, IMU_RDEV),
            (700, "8"): (stat.S_IFCHR | 0o600, OTHER_RDEV),
        },
    )

    rows = scan_processes(proc, SERVICES, {DEVICE: IMU_RDEV}, [])
    by_pid = {row["pid"]: row for row in rows}

    assert set(by_pid) == {100, 300}
    assert by_pid[300]["devices"] == {DEVICE: [9]}


@pytest.mark.parametrize("missing", ["status", "fd"])
def test_missing_status_or_fd_directory_records_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, missing: str
) -> None:
    proc = _proc_root(tmp_path)
    _add_pid(proc, 100, "core", 1, "0::/system.slice/sc-robot-core.service")
    target = _add_pid(
        proc,
        200,
        "nested",
        1,
        "0::/system.slice/sc-robot-core.service/worker.scope",
        ("3",),
    )
    if missing == "status":
        (target / "status").unlink()
    else:
        (target / "fd" / "3").unlink()
        (target / "fd").rmdir()
    _mock_fd_stats(monkeypatch, proc, {})
    errors: list[str] = []

    scan_processes(proc, SERVICES, {DEVICE: IMU_RDEV}, errors)

    assert errors