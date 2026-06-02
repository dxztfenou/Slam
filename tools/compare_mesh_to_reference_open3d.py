#!/usr/bin/env python3
"""Compatibility wrapper for the project-local mesh reference comparison skill."""

from __future__ import annotations

import runpy
import sys
from pathlib import Path


def main() -> int:
    repo_root = Path(__file__).resolve().parents[1]
    script_dir = repo_root / ".agent" / "skills" / "mesh-reference-comparison" / "scripts"
    script_path = script_dir / "compare_mesh_to_reference_open3d.py"
    sys.path.insert(0, str(script_dir))
    runpy.run_path(str(script_path), run_name="__main__")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
