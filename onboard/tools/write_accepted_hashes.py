"""Write gwm_onboard/accepted_sha256.json: every file of the accepted packages and parameters this runtime imports.

Run it only when an accepted version changes by its own authorization. The list is checked at every start, and a test
compares it with the repository's accepted release.
"""
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gwm_onboard import accepted, config, control, perception, records, replay  # noqa: E402,F401

files = sorted(accepted.loaded_files() | set(accepted.CONFIGS.values()))
value = {"release": "v3.9.0-p9-dynamic-fusion", "rule": "SHA-256 of the file with Unix line ends",
         "files": {p: accepted.digest(accepted.REPO / p) for p in files}}
accepted.LIST.write_text(json.dumps(value, indent=1) + "\n", encoding="utf-8", newline="\n")
print(len(files), "files")
