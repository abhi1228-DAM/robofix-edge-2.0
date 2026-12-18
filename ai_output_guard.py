"""Deterministic guardrails for Qwen explanations before display to operators."""
from __future__ import annotations

import re
from typing import Any

from telemetry_diagnosis import diagnose_telemetry


def _telemetry_fallback(assessments: dict[str, dict[str, Any]]) -> str:
    sections = [
        "### Deterministic Telemetry Assessment",
        "The free-form AI explanation was withheld because it conflicted with the deterministic monitoring result.",
    ]
    for topic, assessment in assessments.items():
        diagnosis = diagnose_telemetry(assessment)
        sections.extend([
            f"#### {topic}",
            f"- **Status:** {diagnosis['status']}",
            f"- **Severity:** {diagnosis['severity']}",
            f"- **Assessment:** {diagnosis['summary']}",
        ])
        for item in diagnosis.get("evidence", []):
            sections.append(f"- {item}")
        if diagnosis.get("possible_causes"):
            sections.append("- **Possible causes (unconfirmed):**")
            sections.extend(f"  - {item}" for item in diagnosis["possible_causes"])
        if diagnosis.get("recommended_steps"):
            sections.append("- **Recommended read-only checks:**")
            sections.extend(f"  - {item}" for item in diagnosis["recommended_steps"])
    sections.append(
        "\n**Guardrail:** The deterministic status is authoritative. "
        "Qwen output is advisory and must not override it."
    )
    return "\n".join(sections)


def _contains_contradictory_tolerance_claim(text: str, status: str, within: bool | None) -> bool:
    lowered = text.lower()
    normalised = " ".join(re.sub(r"[^a-z0-9]+", " ", lowered).split())
    false_tolerance_field = "within configured tolerance false" in normalised
    true_tolerance_field = "within configured tolerance true" in normalised
    says_within = any(
        phrase in lowered
        for phrase in (
            "within the configured deviation tolerance",
            "within the expected deviation tolerance",
            "within the configured tolerance",
            "within configured tolerance",
            "within tolerance",
        )
    ) and not false_tolerance_field
    says_outside = any(
        phrase in lowered
        for phrase in (
            "outside the configured deviation tolerance",
            "outside the configured tolerance",
            "not within the configured tolerance",
            "not within tolerance",
        )
    )
    overall_match = re.search(
        r"overall assessment[\s\S]{0,250}?status[\"']?\s*[:=]\s*[\"']?(normal|low|high|inconclusive)\b",
        lowered,
    )
    overall_conflict = bool(overall_match and overall_match.group(1).upper() != status)
    if status in ("LOW", "HIGH"):
        return (
            overall_conflict
            or (within is False and says_within and not says_outside)
            or (within is False and true_tolerance_field)
        )
    if status == "NORMAL":
        return within is True and (says_outside or overall_conflict)
    if status == "INCONCLUSIVE":
        return bool(re.search(
            r"\bconfirmed (?:telemetry )?fault\b|\bstatus\s*[:=]\s*(?:normal|low|high)\b",
            lowered,
        ))
    return False


def guard_telemetry_explanation(
    ai_text: str,
    assessments: dict[str, dict[str, Any]],
) -> tuple[str, dict[str, Any]]:
    """Withhold a free-form explanation that contradicts deterministic statuses."""
    contradictions = []
    for topic, assessment in assessments.items():
        status = assessment.get("status", "INCONCLUSIVE")
        within = assessment.get("within_tolerance")
        if _contains_contradictory_tolerance_claim(ai_text, status, within):
            contradictions.append({"topic": topic, "status": status, "within_tolerance": within})
    if contradictions:
        return _telemetry_fallback(assessments), {
            "accepted": False,
            "reason": "Qwen explanation contradicted the deterministic telemetry status/tolerance.",
            "contradictions": contradictions,
            "fallback": "deterministic_telemetry_assessment",
        }
    return ai_text, {"accepted": True, "reason": None, "contradictions": [], "fallback": None}


def guard_resource_explanation(
    ai_text: str,
    resource_status: str,
    faults: list[dict[str, Any]],
) -> tuple[str, dict[str, Any]]:
    """Ensure the exact deterministic resource result is visible beside Qwen output."""
    if resource_status == "SUCCESS_NO_CONFIGURED_FAULTS":
        sentence = "No configured missing-resource faults were detected."
        if sentence.lower() not in ai_text.lower():
            text = (
                "### Authoritative deterministic result\n"
                "**Status:** SUCCESS_NO_CONFIGURED_FAULTS\n"
                f"**Finding:** {sentence}\n\n"
                + ai_text
            )
            return text, {
                "accepted": False,
                "reason": "The required deterministic no-missing-resource finding was absent from Qwen's explanation.",
                "fallback": "deterministic_finding_added",
            }
    elif resource_status == "CONFIGURED_FAULTS_DETECTED":
        missing = [
            str(item.get("name"))
            for item in faults
            if item.get("name") and str(item.get("name")).lower() not in ai_text.lower()
        ]
        if missing:
            text = (
                "### Authoritative deterministic result\n"
                "**Status:** CONFIGURED_FAULTS_DETECTED\n"
                "**Confirmed configured faults:**\n"
                + "\n".join(f"- {name}" for name in missing)
                + "\n\n"
                + ai_text
            )
            return text, {
                "accepted": False,
                "reason": "Qwen omitted one or more deterministic configured faults.",
                "missing_faults": missing,
                "fallback": "deterministic_faults_added",
            }
    elif resource_status == "INCONCLUSIVE":
        if "inconclusive" not in ai_text.lower():
            text = (
                "### Authoritative deterministic result\n"
                "**Status:** INCONCLUSIVE. Resource discovery is not sufficiently complete to classify configured faults.\n\n"
                + ai_text
            )
            return text, {
                "accepted": False,
                "reason": "Qwen failed to preserve the inconclusive resource-discovery status.",
                "fallback": "deterministic_inconclusive_status_added",
            }
    return ai_text, {"accepted": True, "reason": None, "fallback": None}


def guard_log_explanation(ai_text: str, raw_logs: str) -> tuple[str, dict[str, Any]]:
    """Reject unsupported subsystem guesses and fall back to evidence-only analysis."""
    lowered_logs = raw_logs.lower()
    lowered_text = ai_text.lower()
    unsupported = []
    for term in ("sensor", "battery", "power supply", "motor", "network", "dds", "qos"):
        if term in lowered_text and term not in lowered_logs:
            unsupported.append(term)
    if unsupported:
        lines = raw_logs.splitlines()
        infos = [line for line in lines if re.search(r"\bINFO\b", line, re.I)]
        warnings = [line for line in lines if re.search(r"\bWARN(?:ING)?\b", line, re.I)]
        errors = [line for line in lines if re.search(r"\bERROR\b", line, re.I)]
        def format_lines(items: list[str]) -> str:
            return "\n".join(f"- {line}" for line in items) if items else "None found in the supplied log."
        fallback = "\n".join([
            "### Evidence-only log assessment",
            "**System Health:** Not established from the supplied log.",
            "### INFO Messages",
            format_lines(infos),
            "### Warnings",
            format_lines(warnings),
            "### Errors",
            format_lines(errors),
            "### Possible Causes",
            "The supplied log does not establish a root cause. No additional subsystem cause is inferred.",
            "### Recommended Read-Only Checks",
            "- Inspect the active planner and controller configuration.",
            "- Compare the reported navigation action result with the corresponding Nav2 planner/controller logs.",
            "### Limitations",
            "This assessment classifies only the supplied log lines; it does not establish physical robot health.",
        ])
        return fallback, {
            "accepted": False,
            "reason": "Qwen introduced unsupported subsystem speculation.",
            "unsupported_terms": unsupported,
            "fallback": "evidence_only_log_assessment",
        }
    return ai_text, {"accepted": True, "reason": None, "unsupported_terms": [], "fallback": None}
