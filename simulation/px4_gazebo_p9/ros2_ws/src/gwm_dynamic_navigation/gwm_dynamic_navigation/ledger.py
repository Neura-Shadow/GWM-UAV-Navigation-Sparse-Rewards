"""P9 evidence written by the nodes: the decision ledger (S9, FC-5) and the recorded subscriptions (S10, H8).

The ledger is one JSON line per decision, opened exclusively with a header that names the bound parameters. It is
line-buffered, written after the tick's dispatch, and flushed and `fsync`ed when the node finishes, as P8 did.
"""
import json
import os
from pathlib import Path

from .mission9 import LEDGER


class DecisionLedger:
    def __init__(self, path, params_sha256):
        self.path = Path(path)
        self.stream = self.path.open("x", buffering=1)
        self.records, self.closed = 0, None
        self._line({"ledger": LEDGER, "kind": "header", "params_sha256": params_sha256})

    def _line(self, record):
        self.stream.write(json.dumps(record, sort_keys=True, allow_nan=False) + "\n")
        self.records += 1

    def write(self, pending):
        while pending:
            self._line(pending.pop(0))

    def close(self):
        if self.closed is None:
            self.stream.flush()
            os.fsync(self.stream.fileno())
            self.stream.close()
            self.closed = {"path": str(self.path), "records": self.records, "fsynced": True}
        return self.closed


def record_subscriptions(node, path):
    """Every topic the node subscribes to, for the truth-independence check (B4, S10)."""
    topics = sorted({s.topic_name for s in node.subscriptions})
    with Path(path).open("x") as stream:
        stream.write(json.dumps({"node": node.get_fully_qualified_name(), "topics": topics}, indent=1) + "\n")
        stream.flush()
        os.fsync(stream.fileno())
