"""Deterministic, evidence-based telemetry diagnosis."""

import re


def diagnose_telemetry(assessment, topic_error=None, rtf_error=None):
    """Interpret a telemetry assessment without inventing a root cause."""

    if not isinstance(assessment, dict):
        raise ValueError("Assessment must be a dictionary.")

    topic = assessment.get("topic")

    if (
        not isinstance(topic, str)
        or not re.fullmatch(r"/[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*", topic)
    ):
        raise ValueError("Invalid ROS topic name.")

    status = assessment.get("status", "INCONCLUSIVE")

    if status not in ("NORMAL", "LOW", "HIGH", "INCONCLUSIVE"):
        status = "INCONCLUSIVE"

    evidence = []

    for key, label, unit in (
        ("observed_rate_hz", "Observed frequency", " Hz"),
        ("configured_rate_hz", "Configured frequency", " Hz"),
        ("expected_rate_hz", "RTF-adjusted expected frequency", " Hz"),
        ("real_time_factor", "Gazebo real-time factor", ""),
        ("deviation_percent", "Deviation", "%"),
        ("tolerance_percent", "Configured deviation tolerance", "%"),
        ("within_tolerance", "Within configured tolerance", ""),
    ):
        value = assessment.get(key)
        if value is not None:
            evidence.append(f"{label}: {value}{unit}")

    message = assessment.get("message")
    if message:
        evidence.append(f"Telemetry assessment: {message}")

    if topic_error:
        evidence.append(f"Topic collection note: {str(topic_error)[:500]}")

    if rtf_error:
        evidence.append(f"Gazebo collection note: {str(rtf_error)[:500]}")

    commands = [
        f"ros2 topic info -v {topic}",
        f"timeout 8s ros2 topic hz --wall-time {topic}",
        "ign topic -i -t /world/diff_drive/stats",
        "timeout 8s ign topic -e -t /world/diff_drive/stats",
    ]

    result = {
        "topic": topic,
        "status": status,
        "severity": "INFO",
        "title": "",
        "summary": "",
        "evidence": evidence,
        "possible_causes": [],
        "recommended_steps": [],
        "verification_steps": [],
        "read_only_commands": [],
        "fix_required": False,
        "needs_review": False,
    }

    if status == "NORMAL":
        result.update({
            "title": "No telemetry frequency error detected",
            "summary": (
                "The observed frequency is within the configured "
                "RTF-adjusted tolerance. No corrective change is indicated."
            ),
            "verification_steps": [
                "Continue monitoring the topic.",
                "Repeat the measurement if simulation conditions change.",
            ],
        })

    elif status == "LOW":
        result.update({
            "severity": "WARNING",
            "title": "Telemetry frequency below expected rate",
            "summary": (
                "The measured receiving frequency is below the "
                "RTF-adjusted expectation. The discrepancy is confirmed, "
                "but its root cause has not yet been established."
            ),
            "possible_causes": [
                "The active Gazebo model may have an unexpected "
                "publication-frequency setting.",
                "Gazebo scheduling or simulation performance may "
                "be limiting message publication.",
                "If source-side publication is normal, ROS-Gazebo bridge, "
                "DDS or QoS behaviour may contribute to message loss or delay.",
            ],
            "recommended_steps": [
                "Confirm the intended publication frequency in the "
                "active model configuration.",
                "Compare Gazebo source-side frequency with ROS 2 "
                "receiving frequency over comparable time windows.",
                "If both rates are low, inspect the active plugin "
                "frequency setting and Gazebo real-time factor.",
                "If Gazebo publishes normally but ROS receives fewer "
                "messages, inspect bridge logs, DDS discovery and QoS.",
                "Only propose a backed-up configuration correction "
                "after confirming an incorrect setting. Require "
                "human approval before changing it.",
            ],
            "verification_steps": [
                "Repeat the Gazebo and ROS 2 frequency measurements.",
                "Collect fresh real-time-factor samples.",
                "Confirm the receiving frequency is within tolerance.",
            ],
            "read_only_commands": commands,
            "fix_required": True,
        })

    elif status == "HIGH":
        result.update({
            "severity": "REVIEW",
            "title": "Telemetry frequency above expected rate",
            "summary": (
                "The observed frequency exceeds the RTF-adjusted "
                "expectation. Review the active baseline and publishers "
                "before proposing a change."
            ),
            "possible_causes": [
                "The configured baseline may differ from the active model.",
                "Multiple publishers may be contributing messages.",
                "The active plugin configuration may differ from "
                "the inspected configuration.",
            ],
            "recommended_steps": [
                "Confirm the active model publication-frequency setting.",
                "Inspect ROS 2 publisher information.",
                "Compare Gazebo source-side and ROS receiving-side rates.",
                "Do not reduce the frequency unless the project "
                "specification requires it.",
            ],
            "verification_steps": [
                "Repeat measurements and inspect publisher information.",
                "Confirm the configured baseline matches the active model.",
            ],
            "read_only_commands": commands,
            "needs_review": True,
        })

    else:
        result.update({
            "severity": "UNKNOWN",
            "title": "Telemetry diagnosis inconclusive",
            "summary": (
                "There is insufficient valid measurement data to "
                "determine whether this topic has a frequency problem."
            ),
            "possible_causes": [
                "No messages arrived during the observation window.",
                "The ROS topic or Gazebo statistics source is unavailable.",
                "The measurement command may have timed out or failed.",
            ],
            "recommended_steps": [
                "Confirm the ROS 2 environment is running.",
                "Check whether the topic exists and has an active publisher.",
                "Check whether Gazebo statistics are available.",
                "Collect fresh measurements before deciding a fault exists.",
            ],
            "verification_steps": [
                "Obtain valid topic-frequency measurements.",
                "Obtain valid Gazebo real-time-factor samples.",
                "Repeat the assessment using complete evidence.",
            ],
            "read_only_commands": commands,
        })

    return result


def calculate_frequency_percentages(
    observed_rate_hz,
    configured_rate_hz,
    expected_rate_hz,
):
    """Calculate observed frequency against both baselines."""

    def percentage(numerator, denominator):
        import math

        if isinstance(numerator, bool) or isinstance(denominator, bool):
            return None

        try:
            numerator = float(numerator)
            denominator = float(denominator)
        except (TypeError, ValueError):
            return None

        if (
            not math.isfinite(numerator)
            or not math.isfinite(denominator)
            or numerator < 0
            or denominator <= 0
        ):
            return None

        return round((numerator / denominator) * 100, 2)

    return {
        "observed_as_percent_of_configured_baseline": percentage(
            observed_rate_hz, configured_rate_hz
        ),
        "observed_as_percent_of_rtf_adjusted_expected": percentage(
            observed_rate_hz, expected_rate_hz
        ),
    }
