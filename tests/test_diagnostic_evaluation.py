from pathlib import Path
import json

from scripts.evaluate_diagnostics import evaluate_dataset, predict_case

ROOT = Path(__file__).resolve().parents[1]


def test_all_labelled_diagnostic_fixtures_match_expected_outcomes():
    dataset = json.loads((ROOT / "evaluation" / "diagnostic_cases.json").read_text())
    report = evaluate_dataset(dataset)
    assert report["metrics"]["case_count"] == len(dataset)
    assert all(case["passed"] for case in report["cases"])
    assert report["metrics"]["accuracy"] == 1.0


def test_unavailable_resource_collection_remains_inconclusive():
    case = {
        "domain": "resources",
        "expected": "INCONCLUSIVE",
        "evidence": {
            "nodes": "Command failed with exit code 127",
            "topics": "/clock",
            "expected_nodes": ["/ros_gz_bridge"],
            "expected_topics": ["/clock"],
        },
    }
    predicted, _ = predict_case(case)
    assert predicted == "INCONCLUSIVE"


def test_invalid_telemetry_measurement_remains_inconclusive():
    case = {
        "domain": "telemetry",
        "expected": "INCONCLUSIVE",
        "evidence": {
            "topic": "/model/vehicle_blue/odometry",
            "observed_rate_hz": None,
            "configured_rate_hz": 20.0,
            "rtf_samples": [1.0],
        },
    }
    predicted, _ = predict_case(case)
    assert predicted == "INCONCLUSIVE"
