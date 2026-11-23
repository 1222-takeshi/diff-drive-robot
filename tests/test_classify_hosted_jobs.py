import importlib.util
from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "classify_hosted_jobs", ROOT / "scripts" / "ci" / "classify_hosted_jobs.py"
)
classify_hosted_jobs = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(classify_hosted_jobs)
classify_jobs = classify_hosted_jobs.classify_jobs


def make_job(**overrides):
    job = {
        "name": "checks",
        "status": "completed",
        "conclusion": "success",
        "steps": [{"name": "Run checks"}],
        "runner_id": 123,
        "labels": ["ubuntu-latest"],
        "annotations": [],
    }
    job.update(overrides)
    return job


SELF_HOSTED_LABELS = ["self-hosted", "Linux", "ARM64", "dgx-spark", "diff-drive-robot"]


class ClassifyHostedJobsTests(unittest.TestCase):
    def test_hosted_success(self):
        result = classify_jobs([make_job()], expected_names=["checks"])

        self.assertEqual(result["decision"], "hosted_success")
        self.assertFalse(result["fallback"])

    def test_self_hosted_success_is_not_recorded_as_hosted(self):
        job = make_job(labels=SELF_HOSTED_LABELS)

        result = classify_jobs([job], expected_names=["checks"])

        self.assertEqual(result["decision"], "self_hosted_success")
        self.assertFalse(result["fallback"])

    def test_missing_labels_keep_hosted_behavior(self):
        job = make_job()
        del job["labels"]

        result = classify_jobs([job], expected_names=["checks"])

        self.assertEqual(result["decision"], "hosted_success")

    def test_self_hosted_failure_is_a_hard_failure(self):
        job = make_job(conclusion="failure", labels=SELF_HOSTED_LABELS)

        result = classify_jobs([job], expected_names=["checks"])

        self.assertEqual(result["decision"], "hard_failure")
        self.assertFalse(result["fallback"])

    def test_billing_failure_still_falls_back(self):
        job = make_job(
            conclusion="failure",
            steps=[],
            runner_id=0,
            labels=[],
            annotations=[
                {
                    "annotation_level": "failure",
                    "message": (
                        "The job was not started because account payments have "
                        "failed and the spending limit needs to be increased."
                    ),
                }
            ],
        )

        result = classify_jobs([job], expected_names=["checks"])

        self.assertEqual(result["decision"], "billing_fallback")
        self.assertTrue(result["fallback"])

    def test_hosted_failure_without_billing_evidence_is_a_hard_failure(self):
        result = classify_jobs(
            [make_job(conclusion="failure")], expected_names=["checks"]
        )

        self.assertEqual(result["decision"], "hard_failure")
        self.assertFalse(result["fallback"])


class FallbackWorkflowRecordingTests(unittest.TestCase):
    def test_fallback_records_self_hosted_success_separately(self):
        workflow = (ROOT / ".github" / "workflows" / "ci-fallback.yml").read_text()

        self.assertIn("decision == 'self_hosted_success'", workflow)
        self.assertIn('--title "Self-hosted CI passed"', workflow)
        self.assertIn("decision == 'hosted_success'", workflow)
        self.assertIn('--title "GitHub-hosted CI passed"', workflow)


if __name__ == "__main__":
    unittest.main()
