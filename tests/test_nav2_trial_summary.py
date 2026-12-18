import csv
from pathlib import Path

from scripts.summarize_nav2_trials import summarize


def test_summary_counts_only_verified_arrivals(tmp_path: Path):
    path = tmp_path / "trials.csv"
    fields = ["action_status", "goal_completion_verified", "final_position_error_m", "elapsed_wall_s"]
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerow({"action_status":"SUCCEEDED","goal_completion_verified":"1","final_position_error_m":"0.04","elapsed_wall_s":"5.0"})
        writer.writerow({"action_status":"SUCCEEDED","goal_completion_verified":"0","final_position_error_m":"0.20","elapsed_wall_s":"8.0"})
        writer.writerow({"action_status":"ABORTED","goal_completion_verified":"0","final_position_error_m":"","elapsed_wall_s":"3.0"})
    result = summarize(path)
    assert result["attempts"] == 3
    assert result["nav2_action_successes"] == 2
    assert result["verified_goal_arrivals"] == 1
    assert result["verified_success_rate"] == 1 / 3
    assert result["all_verified"] is False
