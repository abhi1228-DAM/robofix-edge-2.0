#!/usr/bin/env python3
"""Evaluate deterministic RoboFix diagnostics against labelled synthetic fixtures.

This evaluates the deterministic resource/telemetry layer only. It does not
measure Qwen explanation accuracy, Gazebo field performance, or real-world
robot fault-detection accuracy.
"""
from __future__ import annotations
import argparse
import json
from pathlib import Path
from typing import Any

from fault_detector import detect_faults
from telemetry_monitor import analyze_topic_frequency

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DATASET = ROOT / "evaluation" / "diagnostic_cases.json"
LABELS = ("NORMAL", "FAULT", "INCONCLUSIVE")


def _resource_collection_is_usable(nodes: str, topics: str) -> bool:
    node_text, topic_text = (nodes or "").lower(), (topics or "").lower()
    if not node_text.strip() or any(token in node_text for token in
            ("inconclusive", "(no results)", "command failed", "timed out")):
        return False
    if not topic_text.strip() or any(token in topic_text for token in
            ("(no results)", "command failed", "timed out")):
        return False
    return True


def predict_case(case: dict[str, Any]) -> tuple[str, dict[str, Any]]:
    domain = case.get("domain")
    evidence = case.get("evidence") or {}
    if domain == "resources":
        nodes, topics = str(evidence.get("nodes", "")), str(evidence.get("topics", ""))
        if not _resource_collection_is_usable(nodes, topics):
            return "INCONCLUSIVE", {"reason": "Resource collection is incomplete or failed."}
        faults = detect_faults(
            {"ROS 2 Nodes": nodes, "ROS 2 Topics": topics},
            expected_nodes=evidence.get("expected_nodes", []),
            expected_topics=evidence.get("expected_topics", []),
        )
        return ("FAULT" if faults else "NORMAL"), {"faults": faults}
    if domain == "telemetry":
        assessment = analyze_topic_frequency(
            topic=evidence.get("topic"),
            observed_rate_hz=evidence.get("observed_rate_hz"),
            configured_rate_hz=evidence.get("configured_rate_hz"),
            rtf_samples=evidence.get("rtf_samples"),
            tolerance=float(evidence.get("tolerance", 0.20)),
        )
        predicted = ("NORMAL" if assessment["status"] == "NORMAL"
                     else "FAULT" if assessment["status"] in ("LOW", "HIGH")
                     else "INCONCLUSIVE")
        return predicted, {"assessment": assessment}
    return "INCONCLUSIVE", {"reason": f"Unsupported evaluation domain: {domain!r}"}


def _divide(numerator: float, denominator: float) -> float:
    return numerator / denominator if denominator else 0.0


def calculate_metrics(rows: list[dict[str, Any]]) -> dict[str, Any]:
    matrix = {actual: {predicted: 0 for predicted in LABELS} for actual in LABELS}
    correct = 0
    for row in rows:
        actual, predicted = row["expected"], row["predicted"]
        matrix[actual][predicted] += 1
        correct += int(actual == predicted)
    per_class = {}
    for label in LABELS:
        tp = matrix[label][label]
        fp = sum(matrix[other][label] for other in LABELS if other != label)
        fn = sum(matrix[label][other] for other in LABELS if other != label)
        precision, recall = _divide(tp, tp + fp), _divide(tp, tp + fn)
        f1 = _divide(2 * precision * recall, precision + recall)
        per_class[label] = {
            "precision": round(precision, 4), "recall": round(recall, 4),
            "f1": round(f1, 4), "support": sum(matrix[label].values()),
        }
    total = len(rows)
    return {
        "case_count": total,
        "accuracy": round(_divide(correct, total), 4),
        "macro_precision": round(sum(v["precision"] for v in per_class.values()) / len(LABELS), 4),
        "macro_recall": round(sum(v["recall"] for v in per_class.values()) / len(LABELS), 4),
        "macro_f1": round(sum(v["f1"] for v in per_class.values()) / len(LABELS), 4),
        "confusion_matrix": matrix, "per_class": per_class,
    }


def evaluate_dataset(dataset: list[dict[str, Any]]) -> dict[str, Any]:
    rows = []
    for case in dataset:
        expected = case.get("expected")
        if expected not in LABELS:
            raise ValueError(f"Unknown expected label in case {case.get('case_id')}: {expected!r}")
        predicted, details = predict_case(case)
        rows.append({
            "case_id": case.get("case_id"), "domain": case.get("domain"),
            "description": case.get("description"), "expected": expected,
            "predicted": predicted, "passed": predicted == expected, "details": details,
        })
    return {
        "evaluation_scope": "synthetic labelled fixtures for deterministic resource and telemetry rules only",
        "not_evaluated": [
            "Qwen natural-language explanation accuracy",
            "real Gazebo fault-injection performance",
            "physical robot performance or safety",
        ],
        "metrics": calculate_metrics(rows), "cases": rows,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, default=DEFAULT_DATASET)
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()
    dataset = json.loads(args.dataset.read_text(encoding="utf-8"))
    if not isinstance(dataset, list) or not dataset:
        raise SystemExit("Evaluation dataset must be a non-empty JSON array.")
    result = evaluate_dataset(dataset)
    metrics = result["metrics"]
    print("RoboFix deterministic diagnostic fixture evaluation")
    print(f"Scope: {result['evaluation_scope']}")
    print(f"Cases: {metrics['case_count']}")
    print(f"Accuracy: {metrics['accuracy']:.1%}")
    print(f"Macro precision / recall / F1: {metrics['macro_precision']:.3f} / {metrics['macro_recall']:.3f} / {metrics['macro_f1']:.3f}")
    print("Confusion matrix (rows=expected, columns=predicted):")
    print("expected\\predicted," + ",".join(LABELS))
    for label in LABELS:
        print(label + "," + ",".join(str(metrics["confusion_matrix"][label][p]) for p in LABELS))
    print("Case results:")
    for row in result["cases"]:
        status = "PASS" if row["passed"] else "FAIL"
        print(f"  {status} {row['case_id']} {row['expected']} -> {row['predicted']}: {row['description']}")
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        print(f"JSON report: {args.json_out}")
    print("Fixture score only; not general diagnostic accuracy or Qwen accuracy.")
    return 0 if all(row["passed"] for row in result["cases"]) else 1


if __name__ == "__main__":
    raise SystemExit(main())
