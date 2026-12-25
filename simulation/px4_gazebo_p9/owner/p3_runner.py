"""P9 namespace-owner entry shim (not the P3 runner).

`p9_namespace_owner.py` is a byte-identical copy of the P3 owner, whose SHA-256 the unattended QGC build pins. Its
code does `from p3_runner import main` from its own directory, which resolves here and dispatches to the P9 runner.
The shim lives in `owner/`, not `scripts/`, because the P9 V0 runner imports the real P3 runner by name with
`scripts/` first on its path. The accepted P7-E runner, and through it the frozen P7 runner and the accepted P5, P4
and P3 runners, are imported by `p9_runner.py` from their own paths.
"""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from p9_runner import main  # noqa: E402,F401
