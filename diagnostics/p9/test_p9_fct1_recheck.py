"""F-CT-1 re-check (`p9_fct1_recheck.py`) on synthetic runs: the clearance, the tilt supplement, the contact evidence and
the status rule."""
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path[:0] = [str(HERE), str(REPO / "simulation/px4_gazebo_p4/scripts")]
import p9_fct1_recheck as F  # noqa: E402
import p4_worlds  # noqa: E402  (the accepted P4 generator, read-only)

SETTINGS = json.loads((F.P4 / "configs/p4_validation.yaml").read_text())["safety"]
ENVELOPE = json.loads((F.P4 / "configs/p4_avoidance.yaml").read_text())["envelope"]
BOX = {"name": "pillar_a", "center_m": [5.0, 0.0, 2.0], "size_m": [1.0, 1.0, 4.0]}


def world(contact_topic_where, boxes=(BOX,)):
    root = ET.Element("sdf")
    w = ET.SubElement(root, "world", name="default")
    for b in boxes:
        p4_worlds._box(w, b["name"], b["center_m"][:2], b["size_m"][:2], b["size_m"][2], b["center_m"][2])
    if contact_topic_where == "read":  # the place Gazebo reads it, as the P9 worlds write it
        sensor = w.find("model/link/sensor")
        topic = sensor.find("topic")
        sensor.remove(topic)
        sensor.find("contact").append(topic)
    return ET.tostring(root, encoding="unicode")


def fake_run(folder, y=1.5, tilt_deg=0.0, hits=0, stored="match", scope="flight", tag="p4", manifest="c110bd30" + "0" * 56,
             topic="ignored", boxes=(BOX,), world_boxes=None):
    run = folder / f"20261030T000000Z-{tag}-flight-S2-{folder.name}"
    (run / "p4").mkdir(parents=True)
    (run / "world").mkdir()
    half = math.radians(tilt_deg) / 2
    q = [math.cos(half), math.sin(half), 0.0, 0.0]
    rows = [{"stamp_ns": int(n * 2e7), "poses": {F.P4E.VEHICLE: {"position": [x, y, 1.5 if 5 < n < 395 else 0.0], "q_wxyz": q}}}
            for n, x in enumerate(i * 0.025 for i in range(400))]
    (run / "p4/truth_poses.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    (run / "p4/contacts.jsonl").write_text("".join(json.dumps({"contacts": [[F.P4E.VEHICLE + "::base_link::c", "pillar_a::obstacle_link::collision", 1]]}) + "\n" for _ in range(hits)))
    (run / "p4/scenario.json").write_text(json.dumps({"boxes": list(boxes)}))
    (run / "p4/truth-closed.json").write_text(json.dumps({"contact_rows": hits, "subscribed": {"poses": True, "contact:pillar_a": True}}))
    (run / "world/default.sdf").write_text(world(topic, boxes if world_boxes is None else world_boxes))
    (run / "summary.json").write_text(json.dumps({"gate": "B", "frozen_manifest_sha256": manifest, "p4_scope": scope, "status": "passed"}))
    expected = max(y - 0.5, 0.0) - ENVELOPE["r_body_m"] - SETTINGS["truth_motion_allowance_m"] if boxes else None
    value = {"match": expected, "other": (expected or 0) + 0.01, "none": None}[stored]
    (run / "p4-evaluation.json").write_text(json.dumps({"safety": {"min_truth_clearance_m": value, "collisions": hits}}))
    return run, expected


def test_the_clearance_is_recomputed_from_the_retained_truth(tmp_path):
    run, expected = fake_run(tmp_path / "a")
    row = F.recheck(run, SETTINGS, ENVELOPE)
    assert row["min_truth_clearance_m"] == pytest.approx(expected, abs=1e-12) and row["matches_stored"] is True
    assert row["independent_min_truth_clearance_m"] == pytest.approx(expected, abs=1e-12)
    assert row["min_overlap_distance_m"] == pytest.approx(1.0 - 0.39, abs=1e-12)
    assert row["truth_interval_max_s"] == pytest.approx(0.02) and row["tilt_max_deg"] == pytest.approx(0.0, abs=1e-6)
    assert row["contact_rows"] == 0 and row["observer_contact_subscriptions"] == ["contact:pillar_a"]
    assert row["world_contact_topics"] == {"read": 0, "ignored": 1}  # the accepted P4 sensor: F-CT-1
    assert row["files_unchanged"] is True and len(row["truth_sha256"]) == len(row["contacts_sha256"]) == 64
    assert row["declared_is_world"] is True


@pytest.mark.parametrize("world_boxes", [(), ({**BOX, "center_m": [5.0, 0.1, 2.0]},), ({**BOX, "size_m": [1.0, 1.2, 4.0]},),
                                         (BOX, {**BOX, "name": "pillar_b"})])
def test_a_world_that_differs_from_its_declaration_is_caught(tmp_path, world_boxes):
    run, _ = fake_run(tmp_path / "a", world_boxes=world_boxes)
    assert F.recheck(run, SETTINGS, ENVELOPE)["declared_is_world"] is False


def test_the_tilt_supplement_widens_the_envelope(tmp_path):
    run, expected = fake_run(tmp_path / "a", tilt_deg=10.0)
    row = F.recheck(run, SETTINGS, ENVELOPE)
    assert row["tilt_max_deg"] == pytest.approx(10.0)
    assert row["supplement_tilted_min_clearance_m"] == pytest.approx(expected - 0.23 * math.sin(math.radians(10.0)))
    assert row["min_truth_clearance_m"] == pytest.approx(expected)  # the criterion's value is unchanged


def test_contacts_overlaps_and_disagreements_are_caught(tmp_path):
    hit, _ = fake_run(tmp_path / "a", hits=2, topic="read")
    row = F.recheck(hit, SETTINGS, ENVELOPE)
    assert row["contact_rows"] == row["contact_rows_with_vehicle"] == row["observer_contact_rows"] == 2
    assert row["world_contact_topics"] == {"read": 1, "ignored": 0}
    through, _ = fake_run(tmp_path / "b", y=0.3, stored="none")
    row = F.recheck(through, SETTINGS, ENVELOPE)
    assert row["min_overlap_distance_m"] == pytest.approx(-0.39) and row["matches_stored"] is None
    other, _ = fake_run(tmp_path / "c", stored="other")
    assert F.recheck(other, SETTINGS, ENVELOPE)["matches_stored"] is False
    empty, _ = fake_run(tmp_path / "d", boxes=())
    assert "min_truth_clearance_m" not in F.recheck(empty, SETTINGS, ENVELOPE)


def test_the_accepted_sets_are_grouped_by_phase_and_manifest(tmp_path):
    rows = [F.recheck(fake_run(tmp_path / "a")[0], SETTINGS, ENVELOPE),
            F.recheck(fake_run(tmp_path / "b", y=0.3, stored="other")[0], SETTINGS, ENVELOPE),
            F.recheck(fake_run(tmp_path / "c", stored="none", scope="fixture")[0], SETTINGS, ENVELOPE),
            F.recheck(fake_run(tmp_path / "d", manifest="db4c4779" + "0" * 56)[0], SETTINGS, ENVELOPE),  # not accepted
            F.recheck(fake_run(tmp_path / "e", tag="p8", manifest="fe2a0c6e" + "0" * 56, hits=1)[0], SETTINGS, ENVELOPE)]
    out = F.summarise(rows, SETTINGS)
    p4, p8 = out["P4"], out["P8"]
    assert (p4["runs_retained"], p4["flights_retained"], p4["ground_fixtures_with_obstacles"]) == (3, 2, 1)
    assert (p4["flights_compared_with_stored"], p4["flights_matching_stored"]) == (2, 1)  # the overlap run stored another value
    assert p4["overlaps"] == 1 and p4["below_limit"] == 1 and p4["contact_rows"] == 0
    assert p8["runs_retained"] == 1 and p8["contact_rows"] == 1 and out["P5"]["runs_retained"] == 0
    whole = F.overall(rows)
    assert whole["runs"] == 5 and whole["overlaps"] == 1 and whole["contact_sensors_topic_where_ignored"] == 5


def test_the_accepted_table_names_the_accepted_records():
    for name, (tag, prefix, flights, record) in F.ACCEPTED.items():
        text = (REPO / record).read_text(encoding="utf-8")
        assert prefix in text and len(prefix) == 8 and flights > 0, (name, prefix)


def accepted_set(tmp_path, change=None):
    rows = []
    for name, (tag, prefix, flights, _) in F.ACCEPTED.items():
        for k in range(flights):
            rows.append(F.recheck(fake_run(tmp_path / f"{tag}{k}", tag=tag, manifest=prefix + "0" * 56,
                                           **(change or {}).get((name, k), {}))[0], SETTINGS, ENVELOPE))
    return F.summarise(rows, SETTINGS)


def test_the_status_is_re_confirmed_only_when_every_check_holds(tmp_path):
    assert F.status(accepted_set(tmp_path / "a"), SETTINGS) == ("re-confirmed", [])
    state, reasons = F.status(accepted_set(tmp_path / "b", {("P8", 3): {"y": 0.3}, ("P5", 0): {"stored": "other"},
                                                                ("P6", 1): {"hits": 1}, ("P4", 2): {"topic": "read"}}), SETTINGS)
    assert state == "not re-confirmed"
    assert reasons == ["P4: F-CT-1 throughout", "P5: stored clearance reproduced", "P6: F-CT-1 throughout",
                       "P8: clearance within limit"]
    moved = accepted_set(tmp_path / "d", {("P7-E", 5): {"world_boxes": ({**BOX, "center_m": [5.0, 0.3, 2.0]},)}})
    assert F.status(moved, SETTINGS)[1] == ["P7-E: declared boxes are the world's"]
    out = accepted_set(tmp_path / "c")
    out["P7-E"]["flights_retained"] -= 1
    out["P4"]["files_unchanged"] = False
    assert F.status(out, SETTINGS)[1] == ["P4: no run file changed", "P7-E: flights retained"]
