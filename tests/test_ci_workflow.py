from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]


class CiWorkflowTests(unittest.TestCase):
    def test_hosted_checks_are_a_single_named_job(self):
        workflow = (ROOT / ".github/workflows/ci.yml").read_text()

        self.assertIn("group: ci-${{ github.event.pull_request.number || github.run_id }}", workflow)
        self.assertIn("cancel-in-progress: ${{ github.event_name == 'pull_request' }}", workflow)
        self.assertIn("  checks:\n    name: checks", workflow)
        self.assertEqual(workflow.count("actions/checkout@"), 1)
        self.assertEqual(workflow.count("actions/setup-python@"), 1)
        self.assertIn("bash scripts/ci/run-check.sh all", workflow)

    def test_fallback_expects_the_named_hosted_job_and_keeps_roles_separate(self):
        workflow = (ROOT / ".github/workflows/ci-fallback.yml").read_text()

        self.assertIn('--expected "checks"', workflow)
        self.assertIn("diff-drive-robot-gate", workflow)
        self.assertIn("diff-drive-robot-fallback", workflow)
        self.assertIn("cancel-in-progress: false", workflow)


if __name__ == "__main__":
    unittest.main()
