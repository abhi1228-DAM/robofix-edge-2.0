# Olostep Robotics Source Research

RoboFix Edge 2.0 contains an optional Streamlit page that can search official
public robotics documentation through Olostep and display scraped Markdown
passages, source URLs, retrieval status and the Olostep request timestamp.

## What the feature does

- Searches for public ROS 2, Nav2, Gazebo and SLAM Toolbox documentation.
- Restricts accepted results to an allowlist of official documentation hosts and
  selected official source repositories.
- Requests Markdown page content for the returned links and extracts a short
  query-relevant passage for inspection.
- Displays each source URL, passage, retrieval status and human-review flag.
- Shows the created timestamp from the Olostep Search response in UTC. This
  records the retrieval request time; it is not the source page's publication
  date or last-modified date.
- Requests zero data retention for the Search response where supported.
- Marks links without returned page content as unavailable rather than treating
  the link alone as supporting evidence.

The feature uses Olostep's Search endpoint with scrape_options. Search can
return links with embedded markdown_content when scrape options are supplied.
See the [Search API reference](https://docs.olostep.com/api-reference/searches/create)
and [Search feature guide](https://docs.olostep.com/features/search).

## Privacy boundary

Only the single general question entered in the research page is sent to the
research service. The integration module does not accept a diagnostic-evidence
argument and does not inspect Streamlit session state. It never reads or sends
ROS node/topic inventories, logs, telemetry, sensor data, robot state, uploaded
files, personal information or private project records.

Do not paste private logs, credentials, personal data or internal project
material into the research question. This feature is intended for public
documentation discovery only.

## Safety and interpretation

- Research only: it does not execute terminal commands, publish ROS messages,
  send navigation goals, or change simulation settings.
- Retrieved passages are excerpts of fetched Markdown, not a complete copy of
  the source page. Inspect the original URL for context.
- A URL without Markdown content is shown as unavailable and requires manual
  review.
- Every source is marked as requiring human review. A passage is not proof of a
  root cause, a validated repair, or safe robot operation.
- The timestamp displayed is the Olostep Search response's created time, not
  an independently verified page publication/update timestamp.
- The service may return incomplete, stale or incorrect material; compare it
  with the documentation version actually installed in the ROS environment.
- Do not recommend disabling safety checks, bypassing collision checking or
  sending motion commands to a physical robot.

## Account eligibility

**The live integration remains disabled.** Olostep's published Terms contain
conflicting age-eligibility language, and its Privacy Policy says the service is
not directed to people under 18. Do not create an account, obtain or configure
an API key, redeem credits or make API requests unless Olostep has clarified
the applicable requirements in writing and all required guardian permission
has been obtained. Do not bypass account eligibility or consent requirements.

The page stays disabled unless its existing eligibility gate and a private API
credential are present. No key is stored in source code or committed to Git.

## Tests

From the repository root:

    python3 -m pytest -q tests/test_olostep_research.py

All API tests use mocked HTTP responses. They do not call Olostep, require an
account, or consume credits.
