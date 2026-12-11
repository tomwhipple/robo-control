"""No console widget connects a lambda over `self` (or a partial of a bound method) to a signal.

PyQt keeps such a slot alive on the sender; when the sender is a child of `self` that is a reference cycle, and the widget is then
freed by the cyclic collector at an arbitrary allocation, once in the middle of a paint (robo-control#124, the MapCanvas crash).
Slots are bound methods. The Map tab has its own run-time test (test_console_map_lifetime.py); this one reads every console file.
"""
from __future__ import annotations

import ast
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent / "robo" / "console"


def offenders() -> list[str]:
    out = []
    for path in sorted(ROOT.rglob("*.py")):
        tree = ast.parse(path.read_text(), str(path))
        for node in ast.walk(tree):
            if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "connect"):
                continue
            for arg in node.args:
                if isinstance(arg, ast.Lambda) and any(isinstance(n, ast.Name) and n.id == "self" for n in ast.walk(arg)):
                    out.append(f"{path.relative_to(ROOT.parent.parent)}:{node.lineno}: a lambda over self")
                if (isinstance(arg, ast.Call) and isinstance(arg.func, (ast.Name, ast.Attribute)) and getattr(arg.func, "attr", getattr(arg.func, "id", "")) == "partial"
                        and any(isinstance(n, ast.Name) and n.id == "self" for n in ast.walk(arg))):
                    out.append(f"{path.relative_to(ROOT.parent.parent)}:{node.lineno}: a partial over self")
    return out


def test_no_signal_is_connected_to_a_lambda_over_self():
    assert offenders() == []
