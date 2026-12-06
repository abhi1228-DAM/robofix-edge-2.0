"""Source-first robotics documentation research via Olostep Search + page scraping.

Only a general public research question is sent to Olostep. This module never
reads ROS diagnostics, logs, telemetry, or robot state.
"""
from __future__ import annotations

import os
from datetime import datetime, timezone
from typing import Any
from urllib.parse import urlparse

import requests

API_URL = "https://api.olostep.com/v1/searches"
OFFICIAL_DOMAINS = (
    "docs.ros.org",
    "docs.nav2.org",
    "navigation.ros.org",
    "gazebosim.org",
    "github.com",
)
OFFICIAL_GITHUB_REPOSITORIES = {
    ("ros2", "ros2_documentation"),
    ("ros-navigation", "navigation2"),
    ("gazebosim", "docs"),
    ("SteveMacenski", "slam_toolbox"),
}
MAX_QUESTION_CHARS = 1200
MAX_RESULTS = 6
MAX_PASSAGE_CHARS = 1600


class OlostepResearchError(RuntimeError):
    """Raised when Olostep cannot return a usable research response."""


def is_research_enabled(api_key: str, eligibility_confirmed: bool) -> bool:
    """Require a private API key and a separately confirmed eligibility gate."""
    return bool((api_key or "").strip()) and eligibility_confirmed is True


def _validate_question(question: str) -> str:
    cleaned = (question or "").strip()
    if not cleaned:
        raise ValueError("Enter a general robotics research question.")
    if len(cleaned) > MAX_QUESTION_CHARS:
        raise ValueError(f"Keep the research question under {MAX_QUESTION_CHARS} characters.")
    if "\n" in cleaned or "\r" in cleaned:
        raise ValueError(
            "Enter one short, general research question only. Do not paste logs, "
            "diagnostics, telemetry, personal data, or private project material."
        )
    return cleaned


def build_search_payload(question: str) -> dict[str, Any]:
    """Build a public-docs-only Search request; accepts no private evidence parameter."""
    cleaned = _validate_question(question)
    return {
        "query": (
            "Find official technical documentation passages relevant to this robotics "
            "engineering question. Prefer ROS 2, Nav2, Gazebo and SLAM Toolbox primary "
            "documentation. Return relevant page content, not only search-result titles. "
            "Question: " + cleaned
        ),
        "limit": MAX_RESULTS,
        "include_domains": list(OFFICIAL_DOMAINS),
        "scrape_options": {
            "formats": ["markdown"],
            "remove_css_selectors": "default",
            "timeout": 25,
        },
        "zero_data_retention": True,
    }


def _is_official_url(value: Any) -> bool:
    if not isinstance(value, str):
        return False
    parsed = urlparse(value.strip())
    if parsed.scheme != "https" or not parsed.hostname or parsed.username or parsed.password:
        return False
    host = parsed.hostname.lower()
    if host in {
        "docs.ros.org",
        "docs.nav2.org",
        "navigation.ros.org",
        "gazebosim.org",
    }:
        return True
    if host != "github.com":
        return False
    parts = [part for part in parsed.path.split("/") if part]
    return len(parts) >= 2 and (parts[0], parts[1]) in OFFICIAL_GITHUB_REPOSITORIES


def _query_terms(question: str) -> set[str]:
    return {
        token.lower().strip(".,:;!?()[]{}")
        for token in question.replace("/", " ").replace("_", " ").split()
        if len(token.strip(".,:;!?()[]{}")) > 2
    }


def _relevant_passage(markdown: str, question: str) -> str:
    """Select a compact paragraph cluster around query terms from scraped Markdown."""
    text = str(markdown or "").replace("\r\n", "\n").replace("\r", "\n").strip()
    if not text:
        return ""
    blocks = [
        " ".join(part.split())
        for part in text.split("\n\n")
        if part.strip()
    ]
    if not blocks:
        return text[:MAX_PASSAGE_CHARS]

    terms = _query_terms(question)
    best_index = 0
    best_score = -1
    for index, block in enumerate(blocks):
        lowered = block.lower()
        score = sum(1 for term in terms if term in lowered)
        if score > best_score:
            best_score = score
            best_index = index

    selected = blocks[max(0, best_index - 1):best_index + 2]
    passage = "\n\n".join(selected)
    if len(passage) > MAX_PASSAGE_CHARS:
        passage = passage[:MAX_PASSAGE_CHARS].rsplit(" ", 1)[0].rstrip() + "…"
    return passage


def _format_created_timestamp(value: Any) -> str | None:
    """Convert Olostep's response.created epoch to an explicit UTC timestamp."""
    try:
        timestamp = float(value)
        if timestamp <= 0:
            return None
        return datetime.fromtimestamp(timestamp, tz=timezone.utc).isoformat(timespec="seconds")
    except (TypeError, ValueError, OverflowError, OSError):
        return None


def _parse_search_payload(payload: dict[str, Any], question: str) -> dict[str, Any]:
    result = payload.get("result", {})
    if not isinstance(result, dict):
        result = {}
    raw_links = result.get("links", [])
    if not isinstance(raw_links, list):
        raw_links = []

    request_created_at = _format_created_timestamp(payload.get("created"))
    request_id = payload.get("id")
    sources: list[dict[str, Any]] = []
    seen_urls: set[str] = set()

    for item in raw_links:
        if not isinstance(item, dict):
            continue
        url = str(item.get("url", "")).strip()
        if not _is_official_url(url) or url in seen_urls:
            continue
        seen_urls.add(url)

        markdown = item.get("markdown_content")
        if not isinstance(markdown, str):
            markdown = ""
        passage = _relevant_passage(markdown, question)
        content_available = bool(passage)
        sources.append({
            "title": str(item.get("title") or urlparse(url).netloc)[:240],
            "url": url,
            "description": str(item.get("description") or "")[:700],
            "passage": passage,
            "retrieval_status": (
                "content_retrieved" if content_available else "content_unavailable"
            ),
            "review_status": "human_review_required",
            "retrieved_at_utc": request_created_at,
        })
        if len(sources) >= MAX_RESULTS:
            break

    unavailable_count = sum(
        1 for source in sources if source["retrieval_status"] == "content_unavailable"
    )
    notices: list[str] = []
    if not sources:
        notices.append(
            "No results from the configured official-source allowlist were returned."
        )
    if unavailable_count:
        notices.append(
            f"{unavailable_count} official reference(s) had no scraped passage in the response; "
            "open the source manually and review it."
        )
    if request_created_at is None:
        notices.append(
            "Olostep did not return a usable request-created timestamp; retrieval time is unavailable."
        )

    credits = payload.get("credits_consumed")
    if not isinstance(credits, (int, float)):
        credits = None

    return {
        "sources": sources,
        "request_id": request_id if isinstance(request_id, str) else None,
        "retrieved_at_utc": request_created_at,
        "credits_consumed": credits,
        "notices": notices,
    }


def run_robotics_research(
    question: str,
    api_key: str | None = None,
    timeout_seconds: int = 90,
) -> dict[str, Any]:
    """Search and scrape official docs once; never transmits app telemetry."""
    key = (api_key or os.getenv("OLOSTEP_API_KEY", "")).strip()
    eligibility_confirmed = (
        os.getenv("OLOSTEP_ELIGIBILITY_CONFIRMED", "").strip().lower() == "true"
    )
    if not is_research_enabled(key, eligibility_confirmed):
        raise OlostepResearchError(
            "Olostep research is locked. It requires a private key and confirmed eligibility. "
            "Do not create an account, configure credentials, or make API requests until "
            "Olostep clarifies the applicable eligibility requirements in writing."
        )

    body = build_search_payload(question)
    headers = {
        "Authorization": "Bearer " + key,
        "Content-Type": "application/json",
    }
    try:
        response = requests.post(
            API_URL,
            headers=headers,
            json=body,
            timeout=timeout_seconds,
        )
        response.raise_for_status()
        payload = response.json()
    except requests.Timeout as exc:
        raise OlostepResearchError(
            "Olostep did not respond before the timeout. No automatic retry was made."
        ) from exc
    except requests.HTTPError as exc:
        status = getattr(getattr(exc, "response", None), "status_code", None)
        raise OlostepResearchError(
            "Olostep returned an HTTP error"
            + (f" (status {status})." if status else ".")
            + " Check the service status and account details."
        ) from exc
    except requests.RequestException as exc:
        raise OlostepResearchError(
            "Could not connect to Olostep. Check the network and try again later."
        ) from exc
    except ValueError as exc:
        raise OlostepResearchError("Olostep returned invalid JSON.") from exc

    if not isinstance(payload, dict):
        raise OlostepResearchError("Olostep returned an unexpected response format.")
    return _parse_search_payload(payload, question)
