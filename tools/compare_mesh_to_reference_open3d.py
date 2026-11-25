#!/usr/bin/env python3
"""Entry point for the checked-in mesh reference comparison tools."""

from __future__ import annotations

import runpy
import sys
from pathlib import Path


def main() -> int:
    script_dir = Path(__file__).resolve().parent / "mesh_reference"
    script_path = script_dir / "compare_cloud_to_reference.py"
    sys.path.insert(0, str(script_dir))
    runpy.run_path(str(script_path), run_name="__main__")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
