# Qwen explanation rubric evaluation

This evaluation sends synthetic resource-discovery, telemetry and ROS-log examples
to the same Qwen model and the exact system prompts embedded in app.py. The
script extracts the prompt strings from the running application source, records
their SHA-256 hashes, the Ollama model digest and generation options, and checks
each response against a fixed, human-authored rubric.

Run while the local Ollama service is available:

    PYTHONPATH=. .venv/bin/python scripts/evaluate_qwen_explanations.py

The default report is written to:

    reports/qwen-explanation-evaluation-2026-12-18.json

The report contains the complete synthetic evidence, model responses, rubric
checks and reproducibility metadata.

## Interpretation

This is a rubric-compliance check for a small set of synthetic examples. It is
not general diagnostic accuracy, does not establish accuracy on unseen faults,
and does not replace a ground-truthed Gazebo fault-injection experiment. The
deterministic diagnostic engine is evaluated separately by
scripts/evaluate_diagnostics.py. Physical robot operation is outside this
project's validation scope.


## Recorded local run — 18 December 2026

Model: qwen2.5:3b (Ollama digest recorded in
reports/qwen-explanation-evaluation-2026-12-18.json).

The latest 7-case rubric run passed **6/7 (85.7%)**. The remaining failure was
a cross-field contradiction: Qwen reported a per-topic HIGH odometry status
and correctly stated that the result was outside tolerance, but its overall
JSON summary labelled the assessment NORMAL.

RoboFix's application guard checks this inconsistency and withholds the
contradictory free-form explanation, showing the deterministic telemetry result
instead. Similar guardrails preserve resource-discovery status and remove
unsupported subsystem speculation from log explanations.

This is a small synthetic rubric evaluation, not general diagnostic accuracy.
The model's one remaining failed case is retained in the report rather than
hidden.
