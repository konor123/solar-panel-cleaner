#!/usr/bin/env python3
"""Read-only helper for fast navigation, default parity checks, and targeted tests."""

from __future__ import annotations

import argparse
import ast
import math
import subprocess
import sys
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent
RUNNER_PATH = REPO_ROOT / "src/spc_control/spc_control/vertical_runner.py"
API_PATH = REPO_ROOT / "src/spc_control/spc_control/vertical_api.py"
ROUTE_PATH = REPO_ROOT / "src/spc_control/spc_control/vertical_route.py"
DOCK_PATH = REPO_ROOT / "src/spc_control/spc_control/dock_return.py"
CONTRACT_PATH = REPO_ROOT / "tests/vertical_defaults_contract.py"

TEST_AREAS: dict[str, tuple[str, ...]] = {
    "defaults": (
        "tests/test_vertical_runner.py::test_vertical_runner_defaults_match_contract",
        "tests/test_vertical_runner.py::test_vertical_cli_defaults_and_no_arc_override",
        "tests/test_vertical_api.py::test_vertical_api_plan_start_receipt_live_progress_and_stop",
    ),
    "scales": (
        "tests/test_vertical_runner.py::test_compute_leg_target_counts_by_action",
        "tests/test_vertical_runner.py::test_vertical_runner_defaults_match_contract",
        "tests/test_vertical_runner.py::test_dry_run_completes_full_route_and_writes_artifacts",
        "tests/test_vertical_runner.py::test_return_adds_20pct_extra_reverse_without_delaying_rear_guard",
        "tests/test_vertical_runner.py::test_vertical_cli_defaults_and_no_arc_override",
        "tests/test_vertical_recovery.py::test_shift_accounts_for_measured_coast_without_changing_target",
    ),
    "turn": (
        "tests/test_vertical_runner.py::test_compute_turn_command_directions_and_slowdown",
        "tests/test_vertical_runner.py::test_in_place_turn_commands_are_symmetric",
        "tests/test_vertical_runner.py::test_turn_leg_exits_without_long_motor_free_wait",
        "tests/test_vertical_runner.py::test_turn_to_straight_transition_holds_watchdog_between_initial_driver_queries",
        "tests/test_vertical_runner.py::test_set_tracks_reconfirms_dir_after_reversal",
        "tests/test_vertical_runner.py::test_turn_leg_lead_stop_and_wrong_spin_recovery",
    ),
    "downhill": ("tests/test_vertical_downhill.py",),
    "side_tof": ("tests/test_vertical_tof.py",),
    "recovery": (
        "tests/test_vertical_recovery.py::test_edge_stops_retreats_and_finishes_cleaning_or_resumes_turn",
        "tests/test_vertical_recovery.py::test_retreat_ignores_single_track_threshold_while_other_track_has_negative_inertia",
        "tests/test_vertical_recovery.py::test_repeated_turn_edge_continues_reversing_up_to_limit",
        "tests/test_vertical_recovery.py::test_straight_leg_normal_exit_keeps_watchdog_alive_between_driver_queries",
        "tests/test_vertical_recovery.py::test_shift_lane_edge_reverses_and_immediately_turns_into_vertical_lane",
        "tests/test_vertical_recovery.py::test_shift_lane_edge_clamps_reverse_to_forward_progress_and_keeps_exit_dock_resumed",
    ),
    "dock": (
        "tests/test_dock_return.py::test_return_watchdog_refresh_keeps_enable_gap_below_500ms",
        "tests/test_dock_return.py::test_tof1_120mm_overrides_extra_reverse_and_stops_immediately_without_seating",
        "tests/test_dock_return.py::test_problem1_heavy_slip_and_problem3_blind_and_double_blind_safety",
        "tests/test_dock_return.py::test_dock_return_close_fast_poll_boundary_retry_and_fallback_clamp",
        "tests/test_dock_return.py::test_tof1_cooldown_start_retry_and_probe_auto_recovery",
        "tests/test_vertical_tof.py::test_reverse_to_dock_skips_tof3_and_keeps_tof2",
    ),
    "roller": ("tests/test_vertical_roller.py",),
    "api": ("tests/test_vertical_api.py",),
    "smoke": (
        "tests/test_vertical_runner.py::test_vertical_runner_defaults_match_contract",
        "tests/test_vertical_runner.py::test_dry_run_completes_full_route_and_writes_artifacts",
        "tests/test_vertical_api.py::test_vertical_api_plan_start_receipt_live_progress_and_stop",
        "tests/test_runner_fast.py",
    ),
}

_COMPILE_TARGETS = (RUNNER_PATH, API_PATH, ROUTE_PATH, DOCK_PATH)
_NESTED_FOCUS_METHODS = ("_execute_straight_leg", "_execute_turn_leg", "_front_recovery")
_MISSING = object()


def _detect_python() -> str:
    venv_python = Path.home() / ".venvs" / "vision" / "bin" / "python"
    if venv_python.is_file():
        return str(venv_python)
    return sys.executable


def _parse_module(path: Path) -> tuple[str, ast.Module]:
    source = path.read_text(encoding="utf-8")
    return source, ast.parse(source, filename=str(path))


def _resolve_expr(node: ast.AST | None, symbols: dict[str, Any]) -> Any:
    if node is None:
        return _MISSING
    if isinstance(node, ast.Name):
        return symbols.get(node.id, _MISSING)
    if isinstance(node, ast.Constant):
        return node.value
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.UAdd, ast.USub)):
        val = _resolve_expr(node.operand, symbols)
        if isinstance(val, (int, float)) and not isinstance(val, bool):
            return val if isinstance(node.op, ast.UAdd) else -val
    return _MISSING


def _module_constants(tree: ast.Module, seed: dict[str, Any] | None = None) -> dict[str, Any]:
    values: dict[str, Any] = dict(seed or {})
    for node in tree.body:
        name: str | None = None
        expr: ast.AST | None = None
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            name = node.targets[0].id
            expr = node.value
        elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
            name = node.target.id
            expr = node.value
        if name is None or expr is None:
            continue
        resolved = _resolve_expr(expr, values)
        if resolved is not _MISSING:
            values[name] = resolved
    return values


def _class_field_defaults(tree: ast.Module, class_name: str, symbols: dict[str, Any]) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for node in tree.body:
        if isinstance(node, ast.ClassDef) and node.name == class_name:
            for stmt in node.body:
                if isinstance(stmt, ast.AnnAssign) and isinstance(stmt.target, ast.Name) and stmt.value is not None:
                    resolved = _resolve_expr(stmt.value, symbols)
                    if resolved is not _MISSING:
                        out[stmt.target.id] = resolved
    return out


def _method_kwonly_defaults(
    tree: ast.Module, class_name: str, method_name: str, symbols: dict[str, Any]
) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for node in tree.body:
        if isinstance(node, ast.ClassDef) and node.name == class_name:
            for stmt in node.body:
                if isinstance(stmt, ast.FunctionDef) and stmt.name == method_name:
                    for arg, default in zip(stmt.args.kwonlyargs, stmt.args.kw_defaults):
                        resolved = _resolve_expr(default, symbols)
                        if resolved is not _MISSING:
                            out[arg.arg] = resolved
    return out


def _cli_defaults(tree: ast.Module, symbols: dict[str, Any]) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name == "build_arg_parser":
            for stmt in ast.walk(node):
                if not isinstance(stmt, ast.Call):
                    continue
                if not (isinstance(stmt.func, ast.Attribute) and stmt.func.attr == "add_argument"):
                    continue
                if not stmt.args or not isinstance(stmt.args[0], ast.Constant) or not isinstance(stmt.args[0].value, str):
                    continue
                flag = stmt.args[0].value
                if not flag.startswith("--"):
                    continue
                key = flag[2:].replace("-", "_")
                for kw in stmt.keywords:
                    if kw.arg == "default":
                        resolved = _resolve_expr(kw.value, symbols)
                        if resolved is not _MISSING:
                            out[key] = resolved
    return out


def _values_equal(expected: Any, actual: Any) -> bool:
    if actual is _MISSING:
        return False
    if isinstance(expected, bool) or isinstance(actual, bool):
        return type(expected) is type(actual) and expected == actual
    if isinstance(expected, (int, float)) and isinstance(actual, (int, float)):
        return math.isclose(float(expected), float(actual), rel_tol=1e-9, abs_tol=1e-12)
    return expected == actual


def _load_contract() -> dict[str, Any]:
    _, contract_tree = _parse_module(CONTRACT_PATH)
    for node in contract_tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1:
            if isinstance(node.targets[0], ast.Name) and node.targets[0].id == "EXPECTED_VERTICAL_DEFAULTS":
                value = ast.literal_eval(node.value)
                if isinstance(value, dict):
                    return value
    raise ValueError(f"EXPECTED_VERTICAL_DEFAULTS not found in {CONTRACT_PATH}")


def check_defaults() -> tuple[list[dict[str, Any]], list[str]]:
    contract = _load_contract()
    _, dock_tree = _parse_module(DOCK_PATH)
    dock_consts = _module_constants(dock_tree)
    _, route_tree = _parse_module(ROUTE_PATH)
    route_consts = _module_constants(route_tree)
    _, runner_tree = _parse_module(RUNNER_PATH)
    runner_consts = _module_constants(runner_tree, seed={**dock_consts, **route_consts})
    runner_init = _method_kwonly_defaults(runner_tree, "VerticalTrialRunner", "__init__", runner_consts)
    runner_cli = _cli_defaults(runner_tree, runner_consts)
    _, api_tree = _parse_module(API_PATH)
    api_symbols = {**dock_consts, **route_consts, **runner_consts}
    api_defaults = _class_field_defaults(api_tree, "VerticalDefaults", api_symbols)

    rows: list[dict[str, Any]] = []
    mismatches: list[str] = []
    for key, expected in contract.items():
        const_name = f"DEFAULT_{key.upper()}"
        const_val = runner_consts.get(const_name, route_consts.get(const_name, _MISSING))
        init_val = runner_init.get(key, _MISSING)
        cli_val = runner_cli.get(key, _MISSING)
        api_val = api_defaults.get(key, _MISSING)

        row_bad: list[str] = []
        if const_val is not _MISSING and not _values_equal(expected, const_val):
            row_bad.append(f"const={const_val!r}")
        if not _values_equal(expected, init_val):
            row_bad.append(f"runner_init={init_val!r}" if init_val is not _MISSING else "runner_init=MISSING")
        if not _values_equal(expected, cli_val):
            row_bad.append(f"cli={cli_val!r}" if cli_val is not _MISSING else "cli=MISSING")
        if not _values_equal(expected, api_val):
            row_bad.append(f"api={api_val!r}" if api_val is not _MISSING else "api=MISSING")

        rows.append(
            {
                "key": key,
                "expected": expected,
                "const": const_val,
                "runner_init": init_val,
                "cli": cli_val,
                "api": api_val,
                "ok": not row_bad,
            }
        )
        if row_bad:
            mismatches.append(f"{key} (expected {expected!r}): {', '.join(row_bad)}")
    return rows, mismatches


def _fmt_cell(val: Any) -> str:
    return "-" if val is _MISSING else repr(val)


def format_defaults_report(rows: list[dict[str, Any]], mismatches: list[str]) -> str:
    lines = [
        f"{'key':<24} {'expected':>9} {'const':>9} {'init':>9} {'cli':>9} {'api':>9}  status",
        "-" * 86,
    ]
    for r in rows:
        status = "OK" if r["ok"] else "MISMATCH"
        lines.append(
            f"{r['key']:<24} {_fmt_cell(r['expected']):>9} {_fmt_cell(r['const']):>9} "
            f"{_fmt_cell(r['runner_init']):>9} {_fmt_cell(r['cli']):>9} {_fmt_cell(r['api']):>9}  {status}"
        )
    if mismatches:
        lines.append("")
        lines.append("Mismatches:")
        lines.extend(f"  - {item}" for item in mismatches)
    else:
        lines.append("")
        lines.append(f"OK ({len(rows)}/{len(rows)} matched contract)")
    return "\n".join(lines)


def _enclosing_label(spans: list[tuple[int, int, str]], lineno: int) -> str:
    best: tuple[int, str] | None = None
    for start, end, label in spans:
        if start <= lineno <= end:
            width = end - start
            if best is None or width < best[0]:
                best = (width, label)
    return best[1] if best is not None else "<module>"


def _collect_spans(tree: ast.Module) -> list[tuple[int, int, str]]:
    spans: list[tuple[int, int, str]] = []
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.end_lineno is not None:
            spans.append((node.lineno, node.end_lineno, node.name))
        elif isinstance(node, ast.ClassDef) and node.end_lineno is not None:
            spans.append((node.lineno, node.end_lineno, node.name))
            for item in node.body:
                if isinstance(item, ast.FunctionDef) and item.end_lineno is not None:
                    label = f"{node.name}.{item.name}"
                    spans.append((item.lineno, item.end_lineno, label))
                    if item.name in _NESTED_FOCUS_METHODS:
                        for sub in ast.walk(item):
                            if isinstance(sub, ast.FunctionDef) and sub is not item and sub.end_lineno is not None:
                                spans.append((sub.lineno, sub.end_lineno, f"{label}.{sub.name}"))
    return spans


def _nested_defs(method: ast.FunctionDef) -> list[ast.FunctionDef]:
    out: list[ast.FunctionDef] = []
    for node in ast.walk(method):
        if isinstance(node, ast.FunctionDef) and node is not method:
            out.append(node)
    return sorted(out, key=lambda n: n.lineno)


def _const_prefix_groups(tree: ast.Module) -> list[tuple[str, int, int, int]]:
    groups: dict[str, list[int]] = {}
    for node in tree.body:
        name: str | None = None
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            name = node.targets[0].id
        elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
            name = node.target.id
        if name is None or not name.isupper() or name.startswith("_"):
            continue
        prefix = name.split("_", 1)[0]
        groups.setdefault(prefix, []).append(node.lineno)
    return sorted(
        ((prefix, len(lns), min(lns), max(lns)) for prefix, lns in groups.items()),
        key=lambda item: item[2],
    )


def format_map(query: str | None = None) -> str:
    source, tree = _parse_module(RUNNER_PATH)
    src_lines = source.splitlines()
    if query:
        needle = query.lower()
        spans = _collect_spans(tree)
        matched_syms: list[str] = []
        for node in tree.body:
            if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
                name = node.targets[0].id
                if name.isupper() and needle in name.lower():
                    matched_syms.append(f"CONST {name} (L{node.lineno})")
            elif isinstance(node, ast.FunctionDef) and needle in node.name.lower():
                matched_syms.append(f"DEF   {node.name} (L{node.lineno}-L{node.end_lineno})")
            elif isinstance(node, ast.ClassDef):
                if needle in node.name.lower():
                    matched_syms.append(f"CLASS {node.name} (L{node.lineno}-L{node.end_lineno})")
                for item in node.body:
                    if isinstance(item, ast.FunctionDef):
                        if needle in item.name.lower():
                            matched_syms.append(f"DEF   {node.name}.{item.name} (L{item.lineno}-L{item.end_lineno})")
                        for sub in _nested_defs(item):
                            if needle in sub.name.lower():
                                matched_syms.append(
                                    f"NEST  {node.name}.{item.name}.{sub.name} (L{sub.lineno}-L{sub.end_lineno})"
                                )
        hits_by_scope: dict[str, list[str]] = {}
        for idx, line in enumerate(src_lines, start=1):
            if needle in line.lower():
                scope = _enclosing_label(spans, idx)
                hits_by_scope.setdefault(scope, []).append(f"  L{idx}: {line.strip()}")

        out = [f"Query: {query!r} ({RUNNER_PATH.relative_to(REPO_ROOT)})"]
        out.append(f"\nSymbols ({len(matched_syms)}):")
        out.extend(f"  {sym}" for sym in matched_syms or ["(none)"])
        total_hits = sum(len(v) for v in hits_by_scope.values())
        out.append(f"\nLine hits ({total_hits}):")
        for scope, entries in hits_by_scope.items():
            out.append(f"[{scope}]")
            out.extend(entries)
        if total_hits == 0:
            out.append("  (none)")
        return "\n".join(out)

    out = [f"Map: {RUNNER_PATH.relative_to(REPO_ROOT)} ({len(src_lines)} lines)"]
    out.append("\nConstant prefix groups:")
    for prefix, count, start, end in _const_prefix_groups(tree):
        out.append(f"  {prefix:<10} {count:>2}  L{start}-L{end}")

    out.append("\nTop-level classes & methods:")
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.end_lineno is not None:
            out.append(f"  def {node.name:<38} L{node.lineno}-L{node.end_lineno} ({node.end_lineno - node.lineno + 1})")
        elif isinstance(node, ast.ClassDef) and node.end_lineno is not None:
            out.append(f"  class {node.name:<36} L{node.lineno}-L{node.end_lineno} ({node.end_lineno - node.lineno + 1})")
            for item in node.body:
                if isinstance(item, ast.FunctionDef) and item.end_lineno is not None:
                    out.append(
                        f"    def {item.name:<36} L{item.lineno}-L{item.end_lineno} ({item.end_lineno - item.lineno + 1})"
                    )
                    if item.name in _NESTED_FOCUS_METHODS:
                        for sub in _nested_defs(item):
                            if sub.end_lineno is not None:
                                out.append(
                                    f"      nested {sub.name:<31} L{sub.lineno}-L{sub.end_lineno} "
                                    f"({sub.end_lineno - sub.lineno + 1})"
                                )
    return "\n".join(out)


def _dedupe_targets(areas: list[str]) -> list[str]:
    seen: set[str] = set()
    ordered: list[str] = []
    for area in areas:
        for target in TEST_AREAS[area]:
            if target not in seen:
                seen.add(target)
                ordered.append(target)
    return ordered


def _run_test(areas: list[str], *, list_only: bool, dry_run: bool, no_compile: bool) -> int:
    if list_only:
        for name, targets in TEST_AREAS.items():
            print(f"{name}: ({len(targets)})")
            for t in targets:
                print(f"  {t}")
        return 0
    if not areas:
        print("Select at least one area (or use --list). Available:", ", ".join(TEST_AREAS), file=sys.stderr)
        return 2
    unknown = [a for a in areas if a not in TEST_AREAS]
    if unknown:
        print(f"Unknown area(s): {', '.join(unknown)}. Available: {', '.join(TEST_AREAS)}", file=sys.stderr)
        return 2

    py = _detect_python()
    compile_cmd = [py, "-m", "py_compile", *(str(p.relative_to(REPO_ROOT)) for p in _COMPILE_TARGETS)]
    targets = _dedupe_targets(areas)
    pytest_cmd = [py, "-m", "pytest", "-q", *targets]

    if dry_run:
        if not no_compile:
            print(" ".join(compile_cmd))
        print(" ".join(pytest_cmd))
        return 0

    if not no_compile:
        res = subprocess.run(compile_cmd, cwd=REPO_ROOT, check=False)
        if res.returncode != 0:
            return res.returncode
    res = subprocess.run(pytest_cmd, cwd=REPO_ROOT, check=False)
    return res.returncode


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("defaults", help="Check runner/CLI/API defaults against tests/vertical_defaults_contract.py")
    p_map = sub.add_parser("map", help="Show vertical_runner.py structure or locate symbol/call sites")
    p_map.add_argument("query", nargs="?", default=None)
    p_test = sub.add_parser("test", help="Run targeted py_compile and pytest checks by area")
    p_test.add_argument("--list", action="store_true", help="List available areas and targets")
    p_test.add_argument("--dry-run", action="store_true", help="Print commands without running them")
    p_test.add_argument("--no-compile", action="store_true", help="Skip py_compile step")
    p_test.add_argument("areas", nargs="*")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.command == "defaults":
        rows, mismatches = check_defaults()
        print(format_defaults_report(rows, mismatches))
        return 0 if not mismatches else 1
    if args.command == "map":
        print(format_map(args.query))
        return 0
    if args.command == "test":
        return _run_test(args.areas, list_only=args.list, dry_run=args.dry_run, no_compile=args.no_compile)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
