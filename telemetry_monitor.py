"""Evidence-based telemetry frequency analysis for RoboFix Edge 2.0."""

import math
import re
import subprocess
from concurrent.futures import ThreadPoolExecutor
from statistics import median


def _positive_number(value):
    """Return a valid positive finite number, or None."""
    if isinstance(value, bool):
        return None

    try:
        number = float(value)
    except (TypeError, ValueError):
        return None

    if not math.isfinite(number) or number <= 0:
        return None

    return number


def median_real_time_factor(samples):
    """Calculate a robust median from valid real-time-factor samples."""
    if samples is None:
        return None

    valid = []

    for sample in samples:
        value = _positive_number(sample)
        if value is not None:
            valid.append(value)

    return median(valid) if valid else None


def analyze_topic_frequency(
    topic,
    observed_rate_hz,
    configured_rate_hz,
    rtf_samples,
    tolerance=0.20,
):
    """
    Compare observed frequency with configured frequency adjusted by RTF.

    A 20% tolerance is the default initial engineering threshold.
    It should be configurable for each system and topic.
    """
    if not isinstance(topic, str) or not topic.strip():
        raise ValueError("A non-empty topic name is required.")

    if (
        isinstance(tolerance, bool)
        or not isinstance(tolerance, (int, float))
        or not math.isfinite(tolerance)
        or not 0 <= tolerance < 1
    ):
        raise ValueError("Tolerance must be between 0 and 1.")

    observed = _positive_number(observed_rate_hz)
    configured = _positive_number(configured_rate_hz)
    rtf = median_real_time_factor(rtf_samples)

    if observed is None:
        reason = "Observed message frequency is unavailable or invalid."
    elif configured is None:
        reason = "Configured publication frequency is unavailable."
    elif rtf is None:
        reason = "Valid simulation real-time-factor data is unavailable."
    else:
        reason = None

    if reason:
        return {
            "topic": topic,
            "status": "INCONCLUSIVE",
            "observed_rate_hz": observed,
            "configured_rate_hz": configured,
            "real_time_factor": rtf,
            "expected_rate_hz": None,
            "deviation_percent": None,
            "tolerance_percent": round(float(tolerance) * 100, 2),
            "within_tolerance": None,
            "message": reason,
        }

    expected = configured * rtf
    deviation = ((observed - expected) / expected) * 100

    if observed < expected * (1 - tolerance):
        status = "LOW"
        message = "Observed message frequency is below expectation."
    elif observed > expected * (1 + tolerance):
        status = "HIGH"
        message = "Observed message frequency is above expectation."
    else:
        status = "NORMAL"
        message = "Observed message frequency is within tolerance."

    return {
        "topic": topic,
        "status": status,
        "observed_rate_hz": round(observed, 3),
        "configured_rate_hz": round(configured, 3),
        "real_time_factor": round(rtf, 4),
        "expected_rate_hz": round(expected, 3),
        "deviation_percent": round(deviation, 2),
        "tolerance_percent": round(float(tolerance) * 100, 2),
        "within_tolerance": status == "NORMAL",
        "message": message,
    }


# Read-only live telemetry collection.
TELEMETRY_CONTAINER = "autofleet-desktop"

BLUE_ODOMETRY = "/model/vehicle_blue/odometry"
BLUE_LIDAR_SCAN = "/model/vehicle_blue/scan"
GAZEBO_STATS_TOPIC = "/world/diff_drive/stats"


def parse_topic_hz_output(output):
    """Extract the latest valid average rate from ros2 topic hz output."""
    pattern = (
        r"average rate:\s*"
        r"([+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?)"
    )

    values = re.findall(pattern, output or "")

    for value in reversed(values):
        parsed = _positive_number(value)
        if parsed is not None:
            return parsed

    return None


def parse_real_time_factor_samples(output):
    """Extract valid Gazebo real_time_factor values."""
    pattern = (
        r"real_time_factor:\s*"
        r"([+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?)"
    )

    values = re.findall(pattern, output or "")

    return [
        number
        for value in values
        if (number := _positive_number(value)) is not None
    ]


def _run_docker_readonly(command, timeout_seconds):
    """Execute a read-only observation command inside the ROS container."""
    script = (
        "source /opt/ros/humble/setup.bash && "
        + command
    )

    return subprocess.run(
        [
            "docker",
            "exec",
            "--user",
            "ubuntu",
            TELEMETRY_CONTAINER,
            "bash",
            "-lc",
            script,
        ],
        capture_output=True,
        text=True,
        timeout=timeout_seconds,
        check=False,
    )


def _sample_topic_frequency(topic, sample_seconds):
    command = (
        f"timeout {sample_seconds}s "
        f"ros2 topic hz --wall-time {topic}"
    )

    try:
        result = _run_docker_readonly(
            command,
            sample_seconds + 5,
        )

        output = (result.stdout or "") + "\n" + (result.stderr or "")
        rate = parse_topic_hz_output(output)

        error = None
        if rate is None:
            error = (
                output.strip()
                or f"Could not obtain frequency; exit code {result.returncode}."
            )

        return {
            "observed_rate_hz": rate,
            "error": error[:1500] if error else None,
        }

    except (subprocess.TimeoutExpired, FileNotFoundError, OSError) as exc:
        return {
            "observed_rate_hz": None,
            "error": f"{type(exc).__name__}: {exc}",
        }


def _sample_gazebo_rtf(sample_seconds):
    command = (
        f"timeout {sample_seconds}s "
        f"ign topic -e -t {GAZEBO_STATS_TOPIC}"
    )

    try:
        result = _run_docker_readonly(
            command,
            sample_seconds + 5,
        )

        output = (result.stdout or "") + "\n" + (result.stderr or "")
        samples = parse_real_time_factor_samples(output)

        return {
            "samples": samples,
            "error": None if samples else (
                output.strip() or "No valid Gazebo RTF samples received."
            ),
        }

    except (subprocess.TimeoutExpired, FileNotFoundError, OSError) as exc:
        return {
            "samples": [],
            "error": f"{type(exc).__name__}: {exc}",
        }


def collect_live_telemetry(sample_seconds=8, rtf_seconds=8):
    """
    Collect observed odometry and LiDAR frequencies plus Gazebo RTF concurrently.

    All collection commands are read-only. No velocity commands are sent.
    """
    for name, value in (
        ("sample_seconds", sample_seconds),
        ("rtf_seconds", rtf_seconds),
    ):
        if (
            isinstance(value, bool)
            or not isinstance(value, int)
            or not 3 <= value <= 60
        ):
            raise ValueError(f"{name} must be an integer from 3 to 60.")

    with ThreadPoolExecutor(max_workers=3) as executor:
        blue_future = executor.submit(
            _sample_topic_frequency,
            BLUE_ODOMETRY,
            sample_seconds,
        )
        lidar_future = executor.submit(
            _sample_topic_frequency,
            BLUE_LIDAR_SCAN,
            sample_seconds,
        )
        rtf_future = executor.submit(
            _sample_gazebo_rtf,
            rtf_seconds,
        )

        blue = blue_future.result()
        lidar = lidar_future.result()
        rtf = rtf_future.result()

    rtf_samples = rtf["samples"]

    return {
        "topics": {
            BLUE_ODOMETRY: blue,
            BLUE_LIDAR_SCAN: lidar,
        },
        "rtf_samples": rtf_samples,
        "real_time_factor": median_real_time_factor(rtf_samples),
        "rtf_error": rtf["error"],
        "sample_seconds": sample_seconds,
    }
