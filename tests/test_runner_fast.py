import ast
from pathlib import Path

from tools import runner_fast


def test_defaults_check_matches_contract():
    rows, mismatches = runner_fast.check_defaults()
    assert rows
    assert mismatches == []


def test_map_summary_and_query_hits():
    summary = runner_fast.format_map()
    assert "_execute_straight_leg" in summary
    assert "nested " in summary

    hits = runner_fast.format_map("clamp")
    assert "[VerticalTrialRunner._execute_straight_leg" in hits
    assert hits.count("  L") >= 3


def test_all_area_pytest_targets_exist():
    repo_root = Path(runner_fast.REPO_ROOT)
    cache: dict[Path, set[str]] = {}
    for area, targets in runner_fast.TEST_AREAS.items():
        assert targets, f"empty area: {area}"
        for target in targets:
            file_part, sep, node = target.partition("::")
            path = repo_root / file_part
            assert path.is_file(), f"missing test file for {area}: {file_part}"
            if sep:
                if path not in cache:
                    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
                    cache[path] = {n.name for n in tree.body if isinstance(n, ast.FunctionDef)}
                assert node in cache[path], f"missing node {node} in {file_part} ({area})"


def test_cli_list_and_dry_run(capsys):
    assert runner_fast.main(["test", "--list"]) == 0
    listed = capsys.readouterr().out
    assert "defaults:" in listed and "dock:" in listed

    assert runner_fast.main(["test", "--dry-run", "defaults", "dock"]) == 0
    planned = capsys.readouterr().out
    assert "py_compile" in planned
    assert "pytest -q" in planned
