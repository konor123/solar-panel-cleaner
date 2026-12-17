import json
import stat
import subprocess
from types import SimpleNamespace

import pytest

from tools import stage0_audit as audit


def service_output(unit):
    fields = dict.fromkeys(audit.PROPERTIES, "")
    fields.update(Id=unit, MainPID="0", Restart="on-failure", LoadState="loaded")
    return "\n".join(f"{key}={value}" for key, value in fields.items())


@pytest.mark.parametrize("fault", [None, "missing", "not-found", "changed", "timeout"])
def test_systemctl_queries_only_metadata(monkeypatch, fault):
    def run(command, **kwargs):
        assert command[:4] == ["systemctl", "--no-pager", "show", "--all"]
        assert command[4] == "--property=" + ",".join(audit.PROPERTIES)
        assert command[5:] == [*audit.UNITS, "sc-robot-*.service"]
        if fault == "timeout":
            raise subprocess.TimeoutExpired(command, 10)
        blocks = [service_output(u) for u in audit.UNITS]
        if fault == "missing":
            blocks.pop()
        if fault == "not-found":
            blocks[0] = blocks[0].replace("loaded", "not-found")
        if fault == "changed":
            blocks.append(blocks[0].replace("MainPID=0", "MainPID=20"))
        return SimpleNamespace(stdout="\n\n".join(blocks))

    monkeypatch.setattr(subprocess, "run", run)
    errors = []
    services = audit.read_services(errors)
    assert bool(errors) == bool(fault)
    if not fault:
        assert set(services) == set(audit.UNITS)


def test_stat_only_and_incomplete_device_set(monkeypatch):
    def device_stat(path):
        if str(path) == "/dev/imu760":
            raise FileNotFoundError
        mode = stat.S_IFREG if str(path) == "/dev/ttyS5" else stat.S_IFCHR
        return SimpleNamespace(st_mode=mode, st_rdev=10)

    monkeypatch.setattr(audit.Path, "stat", device_stat)
    errors = []
    devices = audit.read_devices(errors)
    assert len(errors) == 3
    assert set(devices) == {"/dev/video47", "/dev/video49"}


@pytest.mark.parametrize("fault", [None, "changed", "permission", "ros"])
def test_snapshot_never_grants_autonomy(monkeypatch, capsys, fault):
    def scan(proc, services, devices, errors):
        if fault == "permission":
            errors.append("permission denied")
        return [{"pid": 7, "devices": {"/dev/ttyS5": [11]}}]

    def graph():
        if fault == "ros":
            raise ImportError
        return {"/cmd_vel": {"publishers": ["/gateway", "/gateway"]}}

    snapshots = iter([{}, {"new": {}} if fault == "changed" else {}])
    monkeypatch.setattr(audit, "read_services", lambda errors: next(snapshots))
    monkeypatch.setattr(audit, "read_devices", lambda errors: {"/dev/ttyS5": 10})
    monkeypatch.setattr(audit, "scan_processes", scan)
    monkeypatch.setattr(audit, "graph_snapshot", graph)
    assert audit.main(["--ros-graph"]) == (2 if fault else 0)
    report = json.loads(capsys.readouterr().out)
    assert report["autonomy"] == "NO-GO"
    assert bool(report["errors"]) == bool(fault)
    assert report["holders"] == {"/dev/ttyS5": [7]}


def test_graph_preserves_duplicate_endpoints_and_namespaces(monkeypatch):
    import sys

    endpoint = SimpleNamespace(node_namespace="/vendor", node_name="gateway")
    calls = []
    node = SimpleNamespace(
        get_publishers_info_by_topic=lambda topic: [endpoint, endpoint],
        get_subscriptions_info_by_topic=lambda topic: [],
        destroy_node=lambda: calls.append("destroy"),
    )
    ros = SimpleNamespace(
        init=lambda **kw: calls.append(kw),
        create_node=lambda name, **kw: node,
        shutdown=lambda: calls.append("shutdown"),
    )
    monkeypatch.setitem(sys.modules, "rclpy", ros)
    monkeypatch.setattr(audit.time, "sleep", lambda seconds: None)
    graph = audit.graph_snapshot()
    assert graph["/pv_hw/mcu/command"]["publishers"] == ["/vendor/gateway"] * 2
    assert calls == [{"args": [], "domain_id": 42}, "destroy", "shutdown"]
