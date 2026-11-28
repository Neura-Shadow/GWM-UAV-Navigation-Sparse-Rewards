"""Evidence Retention Manager: the protection triggers of the retention design §3.4, shared by every lineage.

A lineage supplies each flight's records, and these functions turn them into protection reasons. A flight with any
reason is PROTECTED. One with none may be ELIGIBLE, if its inventory reconciles and its records match the accepted
results. The functions are pure and deterministic: the same records always give the same, sorted reasons, so a
re-derivation at execution time can be compared with the authorization exactly. Nothing is written.
"""
from pathlib import Path

TEXT_SUFFIXES = (".md", ".json", ".jsonl", ".yaml", ".yml", ".py", ".sh", ".txt", ".toml", ".cfg", ".xml")


def flight_reasons(record, assessment=None, explained=()):
    """§3.4 items 2-4 from a frozen flight record and its assessment.

    * not a valid flight, or any failure outcome (every failure is kept: R-2);
    * a safety event or a safety-unverified class;
    * a mission failure class;
    * an integrity event, except the items in `explained` (an item a reconciliation explains on every flight);
    * a stop reason of the classifier or the assessment."""
    record, assessment = record or {}, assessment or {}
    classes, metrics = record.get("classes") or {}, record.get("metrics") or {}
    reasons = []
    if record.get("validity") != "valid":
        reasons.append("not a valid flight: %s" % record.get("validity"))
    if record.get("outcome") != "goal_success":
        reasons.append("failure: %s" % (metrics.get("abort_reason") or metrics.get("p2_failure") or record.get("outcome")))
    if classes.get("safety_events") or classes.get("safety_unverified"):
        reasons.append("safety incident: %s" % ",".join(sorted(set(classes.get("safety_events") or [])
                                                                | set(classes.get("safety_unverified") or []))))
    if classes.get("mission_failures"):
        reasons.append("mission failure: %s" % ",".join(sorted(set(classes["mission_failures"]))))
    other = sorted({i for i in classes.get("integrity_events") or [] if i not in set(explained)})
    if other:
        reasons.append("integrity event: %s" % ",".join(other))
    stops = sorted(set(record.get("stop_reasons") or []) | set(assessment.get("stop_reasons") or []))
    if stops:
        reasons.append("stop rule: %s" % ",".join(stops))
    return reasons


def text_files(roots, skip_names=()):
    """Every text file under the given roots (files or directories), without symlinks or skipped names."""
    out = []
    for root in roots:
        root = Path(root)
        candidates = [root] if root.is_file() else (sorted(root.rglob("*")) if root.is_dir() else [])
        for p in candidates:
            if p.is_file() and not p.is_symlink() and p.suffix in TEXT_SUFFIXES and "__pycache__" not in p.parts \
                    and not p.name.startswith(tuple(skip_names)):
                out.append(p)
    return out


def named_runs(files, wanted):
    """{run name: [sources]} for each wanted run name that a file names (§3.4 item 5). Unreadable files name all."""
    wanted = set(wanted)
    found = {}
    for p in files:
        try:
            text = p.read_text(encoding="utf-8", errors="replace")
        except OSError:
            for name in wanted:  # fail-closed: a source that cannot be read protects every run
                found.setdefault(name, []).append("unreadable:%s" % p)
            continue
        for name in wanted:  # plain containment: punctuation or quoting around a name cannot hide it
            if name in text:
                found.setdefault(name, []).append(str(p))
    return {k: sorted(v) for k, v in found.items()}
