"""M4A's entry (not the P3 runner).

`p10_namespace_owner.py` is a byte-identical copy of P3's owner, whose SHA-256 is built into the ground station. It runs
`from p3_runner import main` from its own folder, which is this file. P9 does the same.
"""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from runner import main  # noqa: E402,F401
