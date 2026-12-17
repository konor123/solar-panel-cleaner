"""Collect Stage 0 service and device ownership evidence without opening devices."""

import argparse
import json
import os
import stat
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path

UNITS = tuple(
    f"sc-robot-{name}.service"
    for name in ("core", "api", "v63r1-web", "v63r2-web", "c1-encoder", "c1-imu", "c1-scan")
)
PROPERTIES = (
    "Id", "LoadState", "UnitFileState", "ActiveState", "SubState", "MainPID",
    "ControlGroup", "Restart", "NRestarts", "Requires", "Wants", "PartOf",
    "RequiredBy", "WantedBy", "TriggeredBy",
)
DEVICES = ("/dev/ttyS5", "/dev/video49", "/dev/video47", "/dev/imu760")
TOPICS = (
    "/cmd_vel", "/pv_hw/base/cmd_vel", "/pv_hw/mcu/command", "/pv_hw/mcu/status",
    "/pv_hw/tof/status", "/imu/data", "/camera/cam1/image_raw",
    "/camera/sync/cam2/image_raw", "/spc/cmd_candidate", "/spc/cmd_safe",
)


def read_services(errors):
    try:
        result = subprocess.run(
            ["systemctl", "--no-pager", "show", "--all", "--property=" + ",".join(PROPERTIES),
             *UNITS, "sc-robot-*.service"],
            capture_output=True, text=True, timeout=10, check=True,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        errors.append(f"systemctl: {type(exc).__name__}")
        return {}

    services = {}
    for block in result.stdout.strip().split("\n\n"):
        fields = dict(line.split("=", 1) for line in block.splitlines() if "=" in line)
        unit = fields.get("Id")
        if not unit or not fields.get("MainPID", "").isdigit():
            errors.append("invalid systemctl response")
            continue
        if (set(PROPERTIES) - fields.keys() or fields["LoadState"] != "loaded"
                or not fields["Restart"]):
            errors.append(f"{unit}: incomplete or not loaded")
        if unit in services and services[unit] != fields:
            errors.append(f"{unit}: changed during query")
        services[unit] = fields
    for unit in sorted(set(UNITS) - services.keys()):
        errors.append(f"{unit}: missing")
    return services


def read_devices(errors):
    devices = {}
    for name in DEVICES:
        try:
            info = Path(name).stat()
        except OSError as exc:
            errors.append(f"{name}: {type(exc).__name__}")
            continue
        if not stat.S_ISCHR(info.st_mode):
            errors.append(f"{name}: not a character device")
            continue
        if info.st_rdev in devices.values():
            errors.append(f"{name}: duplicate device")
        devices[name] = info.st_rdev
    return devices


def device_fds(directory, devices, errors):
    matches = {}
    try:
        # Keep the iterator open while inspecting the audit process's own descriptors.
        with os.scandir(directory) as entries:
            for entry in entries:
                try:
                    info = Path(entry.path).stat()
                except OSError as exc:
                    errors.append(f"{entry.path}: {type(exc).__name__}")
                    continue
                if stat.S_ISCHR(info.st_mode):
                    for name, number in devices.items():
                        if info.st_rdev == number:
                            matches.setdefault(name, []).append(int(entry.name))
    except OSError as exc:
        errors.append(f"{directory}: {type(exc).__name__}")
    return matches


def scan_processes(proc, services, devices, errors):
    roots = {int(s["MainPID"]): unit for unit, s in services.items() if int(s["MainPID"])}
    groups = {s["ControlGroup"]: unit for unit, s in services.items() if s.get("ControlGroup")}
    rows = {}
    try:
        paths = [p for p in proc.iterdir() if p.name.isdecimal()]
    except OSError as exc:
        errors.append(f"{proc}: {type(exc).__name__}")
        return []
    for path in paths:
        pid = int(path.name)
        row = rows[pid] = dict(pid=pid, ppid=None, name=None, service=roots.get(pid))
        try:
            status = (path / "status").read_text(errors="replace")
            fields = dict(line.split(":", 1) for line in status.splitlines() if ":" in line)
            row.update(name=fields["Name"].strip(), ppid=int(fields["PPid"]))
            for line in (path / "cgroup").read_text(errors="replace").splitlines():
                _, controller, group = line.split(":", 2)
                if controller in ("", "name=systemd"):
                    for root, unit in groups.items():
                        if group == root or group.startswith(root + "/"):
                            row["service"] = unit
        except (OSError, KeyError, ValueError) as exc:
            errors.append(f"{path}: {type(exc).__name__}")
        row["devices"] = device_fds(path / "fd", devices, errors)

    for pid in sorted(roots.keys() - rows.keys()):
        errors.append(f"{roots[pid]}: MainPID {pid} missing")
    for row in rows.values():
        parent = row["ppid"]
        seen = set()
        while not row["service"] and parent in rows and parent not in seen:
            seen.add(parent)
            row["service"] = rows[parent]["service"]
            parent = rows[parent]["ppid"]
    selected = [row for row in rows.values() if row["service"] or row["devices"]]
    for row in selected:
        try:
            row["executable"] = (proc / str(row["pid"]) / "exe").readlink().name
        except OSError as exc:
            errors.append(f"PID {row['pid']} exe: {type(exc).__name__}")
    return selected


def graph_snapshot():
    import rclpy

    def names(endpoints):
        return sorted(f"{e.node_namespace.rstrip('/')}/{e.node_name}" for e in endpoints)

    rclpy.init(args=[], domain_id=42)
    try:
        node = rclpy.create_node(
            "spc_stage0_graph_audit", enable_rosout=False, start_parameter_services=False
        )
        try:
            time.sleep(5)
            return {
                topic: {
                    "publishers": names(node.get_publishers_info_by_topic(topic)),
                    "subscribers": names(node.get_subscriptions_info_by_topic(topic)),
                }
                for topic in TOPICS
            }
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ros-graph", action="store_true",
                        help="Include ROS 2 endpoints after 5 s of discovery on domain 42.")
    args = parser.parse_args(argv)
    errors = []
    graph = None
    if args.ros_graph:
        try:
            graph = graph_snapshot()
        except (ImportError, RuntimeError, OSError) as exc:
            errors.append(f"ROS graph: {type(exc).__name__}")
    timestamp = datetime.now(timezone.utc).isoformat()
    services = read_services(errors)
    devices = read_devices(errors)
    processes = scan_processes(Path("/proc"), services, devices, errors)
    if services != read_services(errors) or devices != read_devices(errors):
        errors.append("service or device changed during scan")
    holders = {name: [p["pid"] for p in processes if name in p["devices"]] for name in devices}
    print(json.dumps(dict(
        observed_utc=timestamp, services=services, processes=processes, holders=holders,
        ros_graph=graph, errors=errors, autonomy="NO-GO",
    ), ensure_ascii=True, indent=2))
    return 2 if errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
