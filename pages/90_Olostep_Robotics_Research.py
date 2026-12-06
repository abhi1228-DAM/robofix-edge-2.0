"""Source-backed, public-documentation research page for RoboFix Edge 2.0."""
from __future__ import annotations

import os

import streamlit as st

from olostep_research import (
    OlostepResearchError,
    is_research_enabled,
    run_robotics_research,
)

st.set_page_config(
    page_title="Robotics Source Research | RoboFix Edge 2.0",
    page_icon="🌐",
    layout="wide",
)


def _configured_api_key() -> str:
    key = os.getenv("OLOSTEP_API_KEY", "")
    try:
        key = st.secrets.get("OLOSTEP_API_KEY", key)
    except Exception:
        # No Streamlit secrets file is a normal local-development setup.
        pass
    return str(key or "").strip()


st.title("🌐 Robotics Source Research")
st.caption(
    "Olostep Search + page scraping · Official ROS 2, Nav2, Gazebo and SLAM Toolbox sources"
)

st.info(
    "This feature searches public documentation only. The only user-provided content "
    "sent to the research service is the general question below. RoboFix ROS diagnostics, "
    "logs, telemetry, node/topic inventories and robot state are never read or attached."
)
st.warning(
    "Do not paste private logs, diagnostic output, telemetry, personal information, "
    "tokens or internal project data into the research question."
)

api_key = _configured_api_key()
eligibility_confirmed = (
    os.getenv("OLOSTEP_ELIGIBILITY_CONFIRMED", "").strip().lower() == "true"
)
research_enabled = is_research_enabled(api_key, eligibility_confirmed)

if not eligibility_confirmed:
    st.warning(
        "Live Olostep research remains disabled pending written clarification of the "
        "service's age-eligibility requirements. Do not create an account, configure "
        "credentials, redeem credits or make API requests while this notice remains."
    )
elif not api_key:
    st.info("The eligibility gate is confirmed, but no private API key is configured.")

with st.form("olostep_public_research_form"):
    question = st.text_area(
        "General robotics research question",
        value=(
            "What official ROS 2 and Nav2 documentation explains lifecycle-node "
            "configuration, and which read-only checks are documented?"
        ),
        height=105,
        max_chars=1200,
        help=(
            "Enter one general question about public robotics documentation. "
            "Do not paste ROS logs, telemetry or private data."
        ),
    )
    submitted = st.form_submit_button(
        "Search official documentation",
        type="primary",
        use_container_width=True,
        disabled=not research_enabled,
    )

if submitted:
    try:
        with st.spinner("Searching and retrieving public documentation…"):
            result = run_robotics_research(question=question, api_key=api_key)
        st.session_state["olostep_public_research_latest"] = result
    except (OlostepResearchError, ValueError) as exc:
        st.error(str(exc))

result = st.session_state.get("olostep_public_research_latest")
if isinstance(result, dict):
    st.divider()
    st.subheader("Retrieved source evidence")
    sources = result.get("sources", [])
    if not isinstance(sources, list):
        sources = []

    metrics = st.columns(3)
    metrics[0].metric("Official references", len(sources))
    retrieved_count = sum(
        1 for item in sources
        if isinstance(item, dict) and item.get("retrieval_status") == "content_retrieved"
    )
    metrics[1].metric("Pages with content", retrieved_count)
    metrics[2].metric("Credits reported", result.get("credits_consumed") or "Not returned")

    retrieval_time = result.get("retrieved_at_utc")
    if retrieval_time:
        st.caption(
            f"Olostep retrieval-run timestamp: {retrieval_time} (UTC). "
            "This is the API response's request-created time, not the page's publication date."
        )
    else:
        st.warning("The response did not contain a usable retrieval timestamp.")

    request_id = result.get("request_id")
    if request_id:
        st.caption(f"Research request ID: {request_id}")

    for index, source in enumerate(sources, start=1):
        if not isinstance(source, dict):
            continue
        title = str(source.get("title") or f"Official source {index}")
        status = source.get("retrieval_status")
        with st.expander(f"{index}. {title}", expanded=(index == 1)):
            st.markdown(f"[Open original source]({source.get('url', '')})")
            description = source.get("description")
            if description:
                st.write(description)

            if status == "content_retrieved" and source.get("passage"):
                st.success("Page content retrieved · Human review required")
                st.caption(
                    "Supporting excerpt from the retrieved Markdown page. "
                    "Check the original document for full context."
                )
                st.code(str(source["passage"]), language=None)
            else:
                st.warning(
                    "URL found, but page content was unavailable in this response. "
                    "No supporting passage is claimed; open the source and review it manually."
                )

            if source.get("retrieved_at_utc"):
                st.caption(
                    "Retrieval-run timestamp (UTC): " + str(source["retrieved_at_utc"])
                )
            st.caption("Evidence status: Needs human review")

    notices = result.get("notices", [])
    if notices:
        st.markdown("#### Checks requiring attention")
        for notice in notices:
            st.warning(str(notice))
    if not sources:
        st.info("No allowlisted official source results were returned.")

st.divider()
st.caption(
    "Source allowlist: docs.ros.org, docs.nav2.org, navigation.ros.org, "
    "gazebosim.org and selected official robotics repositories on GitHub."
)
st.caption(
    "Search-result snippets and scraped page text can be incomplete or outdated. "
    "A retrieved passage is supporting evidence, not proof of a robot fault or a validated repair."
)
