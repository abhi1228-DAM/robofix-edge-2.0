# RoboFix deterministic diagnostic evaluation

## Evaluation method

The evaluation dataset contains labelled, deterministic synthetic fixtures for:
- ROS 2 expected-node and expected-topic discovery.
- Topic publication frequency compared with an RTF-adjusted baseline.
- Missing or unusable evidence, which must remain INCONCLUSIVE.

Run it from the repository root:

    PYTHONPATH=. .venv/bin/python scripts/evaluate_diagnostics.py

To save a machine-readable report:

    PYTHONPATH=. .venv/bin/python scripts/evaluate_diagnostics.py --json-out reports/diagnostic-fixture-evaluation.json

The script reports accuracy, macro precision, macro recall, macro F1, a confusion
matrix, and the per-case expected/predicted result.

## Important limits

These are controlled software fixtures with known expected outcomes. They verify
that the deterministic rules behave correctly on the listed scenarios. They do
not establish performance on unseen robots, real injected Gazebo faults, or
physical systems. They also do not measure whether Qwen's free-form explanation
is factually correct.

A separate Qwen evaluation must use a fixed prompt, a human-authored reference
answer/rubric, blinded scoring, and recorded model/version/configuration. A real
runtime evaluation must inject one fault at a time in an isolated simulation,
record the source evidence, and compare the output with an independently
verified ground-truth label.

Do not describe the synthetic fixture score as "diagnostic accuracy" without
stating its fixture-only scope.
