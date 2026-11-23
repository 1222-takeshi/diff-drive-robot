import io
import json
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from check_qos import CONTRACT, Endpoint, check_qos, endpoint_row, main  # noqa: E402


def ep(topic, reliability="RELIABLE", durability="VOLATILE", node="/pub",
       history="KEEP_LAST", depth=10):
    return Endpoint(topic, node, reliability, durability, history, depth)


def contract_endpoints():
    return [ep(topic) for topic in CONTRACT]


class CheckQos(unittest.TestCase):
    """AC-Q-1: the published QoS of the sim topics matches the contract."""

    def test_pass_when_all_contract_topics_match(self):
        result = check_qos(contract_endpoints())
        self.assertTrue(result.ok, result.reasons)
        self.assertEqual([], result.reasons)

    def test_uncontracted_topics_are_ignored(self):
        endpoints = contract_endpoints()
        endpoints.append(ep("/camera", reliability="BEST_EFFORT"))
        self.assertTrue(check_qos(endpoints).ok)

    def test_fail_when_a_contract_topic_has_no_publisher(self):
        endpoints = [e for e in contract_endpoints() if e.topic != "/clock"]
        result = check_qos(endpoints)
        self.assertFalse(result.ok)
        self.assertTrue(any("/clock" in r and "no publisher" in r
                            for r in result.reasons))

    def test_fail_on_reliability_mismatch(self):
        endpoints = contract_endpoints()
        endpoints[0] = ep(endpoints[0].topic, reliability="BEST_EFFORT",
                          node="/endpoint")
        result = check_qos(endpoints)
        self.assertFalse(result.ok)
        self.assertTrue(any("reliability" in r and "/endpoint" in r
                            and "BEST_EFFORT" in r for r in result.reasons))

    def test_fail_on_durability_mismatch(self):
        endpoints = [ep("/scan"), ep("/clock", durability="TRANSIENT_LOCAL"),
                     ep("/odom")]
        result = check_qos(endpoints)
        self.assertFalse(result.ok)
        self.assertTrue(any("durability" in r for r in result.reasons))

    def test_every_publisher_of_a_topic_is_judged(self):
        endpoints = contract_endpoints()
        endpoints.append(ep("/scan", reliability="BEST_EFFORT",
                            node="/second"))
        result = check_qos(endpoints)
        self.assertFalse(result.ok)
        self.assertTrue(any("/second" in r for r in result.reasons))

    def test_history_and_depth_are_not_judged(self):
        # Publishers reached through the ROS-TCP-Endpoint report their
        # depth as UNKNOWN; the contract judges reliability/durability.
        endpoints = [Endpoint(t, "/ep", "RELIABLE", "VOLATILE",
                              "UNKNOWN", None) for t in CONTRACT]
        self.assertTrue(check_qos(endpoints).ok)

    def test_custom_contract(self):
        contract = {"/camera": ("BEST_EFFORT", "VOLATILE")}
        endpoints = [ep("/camera", reliability="BEST_EFFORT")]
        self.assertTrue(check_qos(endpoints, contract).ok)
        self.assertFalse(check_qos([], contract).ok)


class EndpointRow(unittest.TestCase):
    def test_row_keeps_all_fields(self):
        row = endpoint_row("/scan", "/endpoint", "RELIABLE", "VOLATILE",
                           "UNKNOWN", None)
        self.assertEqual({"topic": "/scan", "node": "/endpoint",
                          "reliability": "RELIABLE",
                          "durability": "VOLATILE", "history": "UNKNOWN",
                          "depth": None}, row)

    def test_from_row_round_trip(self):
        row = endpoint_row("/odom", "/base_driver", "RELIABLE", "VOLATILE",
                           "KEEP_LAST", 10)
        self.assertEqual(ep("/odom", node="/base_driver"),
                         Endpoint.from_row(row))


class Main(unittest.TestCase):
    def _write(self, payload):
        f = tempfile.NamedTemporaryFile(
            "w", suffix=".json", delete=False, encoding="utf-8")
        json.dump(payload, f)
        f.close()
        self.addCleanup(os.unlink, f.name)
        return f.name

    def test_main_pass(self):
        path = self._write({"endpoints": [
            endpoint_row(t, "/pub", "RELIABLE", "VOLATILE",
                         "KEEP_LAST", 10) for t in CONTRACT]})
        out = io.StringIO()
        with redirect_stdout(out):
            code = main([path])
        self.assertEqual(0, code)
        self.assertIn("PASS", out.getvalue())

    def test_main_fail(self):
        path = self._write({"endpoints": []})
        out = io.StringIO()
        with redirect_stdout(out):
            code = main([path])
        self.assertEqual(1, code)
        self.assertIn("FAIL", out.getvalue())

    def test_main_usage_error(self):
        err = io.StringIO()
        with redirect_stderr(err):
            code = main([])
        self.assertEqual(2, code)

    def test_main_missing_file(self):
        err = io.StringIO()
        with redirect_stderr(err):
            code = main(["/nonexistent/endpoints.json"])
        self.assertEqual(2, code)


if __name__ == "__main__":
    unittest.main()
