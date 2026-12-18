from scripts.evaluate_qwen_explanations import check_rubric


def test_qwen_rubric_accepts_required_facts_and_rejects_forbidden_claims():
    rubric = {
        "required_all": ["LOW", "/model/vehicle_blue/scan"],
        "required_any_groups": [["below expected", "below expectation"]],
        "forbidden": ["confirmed hardware fault"],
    }
    passed = check_rubric(
        "Status: LOW. /model/vehicle_blue/scan is below expected frequency.",
        rubric,
    )
    assert passed["passed"] is True


def test_qwen_rubric_flags_missing_evidence_and_forbidden_hallucination():
    rubric = {
        "required_all": ["INCONCLUSIVE", "/model/vehicle_blue/odometry"],
        "required_any_groups": [["cannot determine", "insufficient valid"]],
        "forbidden": ["confirmed fault"],
    }
    failed = check_rubric(
        "A confirmed fault was detected on the odometry system.",
        rubric,
    )
    assert failed["passed"] is False
    assert failed["missing_required"]
    assert failed["forbidden_found"] == ["confirmed fault"]
