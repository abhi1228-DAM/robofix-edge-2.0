import unittest
from unittest.mock import Mock, patch

import requests

from olostep_research import (
    API_URL,
    OFFICIAL_DOMAINS,
    OlostepResearchError,
    _is_official_url,
    _parse_search_payload,
    build_search_payload,
    is_research_enabled,
    run_robotics_research,
)


class OlostepResearchTests(unittest.TestCase):
    def test_research_requires_private_key_and_eligibility_confirmation(self):
        self.assertFalse(is_research_enabled("", True))
        self.assertFalse(is_research_enabled("test-key", False))
        self.assertFalse(is_research_enabled("   ", True))
        self.assertTrue(is_research_enabled("test-key", True))

    def test_question_is_required_and_bounded(self):
        with self.assertRaises(ValueError):
            build_search_payload("   ")
        with self.assertRaises(ValueError):
            build_search_payload("x" * 1201)

    def test_multiline_input_is_rejected_to_discourage_pasting_private_logs(self):
        with self.assertRaisesRegex(ValueError, "Do not paste logs"):
            build_search_payload("Why is Nav2 not ready?\nnode=controller_server")

    def test_search_payload_requests_official_scraped_markdown_and_zero_retention(self):
        payload = build_search_payload("How does the Nav2 lifecycle manager work?")
        self.assertEqual(payload["limit"], 6)
        self.assertEqual(tuple(payload["include_domains"]), OFFICIAL_DOMAINS)
        self.assertEqual(payload["scrape_options"]["formats"], ["markdown"])
        self.assertTrue(payload["zero_data_retention"])
        self.assertIn("Nav2 lifecycle manager", payload["query"])

    def test_official_source_allowlist_blocks_untrusted_hosts_and_github_repos(self):
        self.assertTrue(_is_official_url("https://docs.ros.org/en/humble/"))
        self.assertTrue(_is_official_url("https://docs.nav2.org/configuration/index.html"))
        self.assertTrue(_is_official_url(
            "https://github.com/SteveMacenski/slam_toolbox"
        ))
        self.assertFalse(_is_official_url("http://docs.ros.org/en/humble/"))
        self.assertFalse(_is_official_url("https://docs.ros.org.attacker.example/"))
        self.assertFalse(_is_official_url("https://github.com/random-user/random-repo"))
        self.assertFalse(_is_official_url("javascript:alert(1)"))

    def test_parser_returns_passage_url_status_and_request_created_timestamp(self):
        payload = {
            "id": "search_test123",
            "created": 1704067200,
            "credits_consumed": 10,
            "result": {
                "links": [
                    {
                        "url": "https://docs.ros.org/en/humble/Concepts/Basic/About-Topics.html",
                        "title": "About topics",
                        "description": "ROS 2 topic documentation",
                        "markdown_content": (
                            "# ROS 2 topics\n\n"
                            "A topic is a named bus over which nodes exchange messages.\n\n"
                            "Publishers send messages to a topic and subscribers receive them."
                        ),
                    },
                    {
                        "url": "https://example.com/not-allowlisted",
                        "title": "Untrusted result",
                        "markdown_content": "This must not be shown.",
                    },
                ]
            },
        }
        result = _parse_search_payload(payload, "ROS 2 topic publishers and subscribers")
        self.assertEqual(result["request_id"], "search_test123")
        self.assertEqual(result["retrieved_at_utc"], "2024-01-01T00:00:00+00:00")
        self.assertEqual(result["credits_consumed"], 10)
        self.assertEqual(len(result["sources"]), 1)
        source = result["sources"][0]
        self.assertEqual(source["retrieval_status"], "content_retrieved")
        self.assertEqual(source["review_status"], "human_review_required")
        self.assertIn("Publishers send messages", source["passage"])
        self.assertEqual(source["retrieved_at_utc"], result["retrieved_at_utc"])

    def test_url_without_markdown_is_visible_as_unavailable(self):
        payload = {
            "created": 1704067200,
            "result": {
                "links": [{
                    "url": "https://gazebosim.org/api/sim/7/namespacegz.html",
                    "title": "Gazebo API reference",
                    "description": "API page without scraped Markdown",
                }]
            },
        }
        result = _parse_search_payload(payload, "Gazebo API")
        self.assertEqual(len(result["sources"]), 1)
        self.assertEqual(result["sources"][0]["retrieval_status"], "content_unavailable")
        self.assertTrue(result["notices"])

    def test_missing_timestamp_is_not_invented(self):
        result = _parse_search_payload({"result": {"links": []}}, "ROS 2")
        self.assertIsNone(result["retrieved_at_utc"])
        self.assertTrue(any("timestamp" in notice for notice in result["notices"]))

    def test_api_request_sends_only_general_question_not_diagnostics(self):
        mock_response = Mock()
        mock_response.json.return_value = {
            "id": "search_1",
            "created": 1704067200,
            "result": {
                "links": [{
                    "url": "https://docs.nav2.org/configuration/index.html",
                    "title": "Nav2 configuration",
                    "markdown_content": "Nav2 configuration guide.",
                }]
            },
        }
        with patch.dict(
            "os.environ", {"OLOSTEP_ELIGIBILITY_CONFIRMED": "true"}
        ), patch("olostep_research.requests.post", return_value=mock_response) as post:
            result = run_robotics_research(
                "How does Nav2 configuration work?",
                api_key="test-secret",
            )
        args, kwargs = post.call_args
        self.assertEqual(args[0], API_URL)
        self.assertEqual(kwargs["headers"]["Authorization"], "Bearer test-secret")
        self.assertIn("query", kwargs["json"])
        self.assertIn("scrape_options", kwargs["json"])
        self.assertNotIn("diagnostic_evidence", kwargs["json"])
        self.assertNotIn("telemetry", kwargs["json"])
        self.assertNotIn("logs", kwargs["json"])
        self.assertEqual(len(result["sources"]), 1)
        mock_response.raise_for_status.assert_called_once()

    def test_missing_eligibility_or_key_fails_without_network_call(self):
        with patch.dict(
            "os.environ",
            {"OLOSTEP_API_KEY": "test-key", "OLOSTEP_ELIGIBILITY_CONFIRMED": "false"},
        ), patch("olostep_research.requests.post") as post:
            with self.assertRaises(OlostepResearchError):
                run_robotics_research("Explain a ROS 2 topic")
        post.assert_not_called()

        with patch.dict(
            "os.environ",
            {"OLOSTEP_API_KEY": "", "OLOSTEP_ELIGIBILITY_CONFIRMED": "true"},
        ), patch("olostep_research.requests.post") as post:
            with self.assertRaises(OlostepResearchError):
                run_robotics_research("Explain a ROS 2 topic", api_key="")
        post.assert_not_called()

    def test_timeout_does_not_retry(self):
        with patch.dict(
            "os.environ", {"OLOSTEP_ELIGIBILITY_CONFIRMED": "true"}
        ), patch(
            "olostep_research.requests.post",
            side_effect=requests.Timeout("timed out"),
        ) as post:
            with self.assertRaises(OlostepResearchError):
                run_robotics_research("Explain a ROS 2 topic", api_key="test-secret")
        post.assert_called_once()


if __name__ == "__main__":
    unittest.main()
