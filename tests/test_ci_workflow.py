from pathlib import Path
import re
import unittest


ROOT = Path(__file__).resolve().parents[1]


def eval_condition(expr, context):
    """Evaluate `A != B || C == D` style expressions against a context."""

    def operand(token):
        token = token.strip()
        if token.startswith("'") and token.endswith("'"):
            return token[1:-1]
        return context[token]

    def compare(term):
        left, op, right = re.fullmatch(r"(.+?)\s*(==|!=)\s*(.+)", term.strip()).groups()
        equal = operand(left) == operand(right)
        return equal if op == "==" else not equal

    return any(compare(term) for term in expr.split("||"))


class CiWorkflowTests(unittest.TestCase):
    def test_hosted_checks_are_a_single_named_job(self):
        workflow = (ROOT / ".github/workflows/ci.yml").read_text()

        self.assertIn("group: ci-${{ github.event.pull_request.number || github.run_id }}", workflow)
        self.assertIn("cancel-in-progress: ${{ github.event_name == 'pull_request' }}", workflow)
        self.assertIn("  checks:\n    name: checks", workflow)
        self.assertEqual(workflow.count("actions/checkout@"), 1)
        self.assertEqual(workflow.count("actions/setup-python@"), 1)
        self.assertIn("bash scripts/ci/run-check.sh all", workflow)

    def test_checks_run_on_the_dgx_self_hosted_runner(self):
        workflow = (ROOT / ".github/workflows/ci.yml").read_text()

        self.assertIn("runs-on: [self-hosted, Linux, ARM64, dgx-spark, diff-drive-robot]", workflow)
        self.assertNotIn("ubuntu-latest", workflow)

    def test_checks_skip_fork_pull_requests(self):
        workflow = (ROOT / ".github/workflows/ci.yml").read_text()
        job = workflow.split("  checks:\n", 1)[1]
        condition = re.search(r"^    if: (.+)$", job, re.M)

        self.assertIsNotNone(condition)
        repo = "owner/repo"
        cases = [
            ("push", repo, True),
            ("pull_request", repo, True),
            ("pull_request", "fork/repo", False),
        ]
        for event, head, expected in cases:
            with self.subTest(event=event, head=head):
                context = {
                    "github.event_name": event,
                    "github.event.pull_request.head.repo.full_name": head,
                    "github.repository": repo,
                }
                self.assertIs(eval_condition(condition.group(1), context), expected)

    def test_checks_use_a_per_run_virtualenv(self):
        workflow = (ROOT / ".github/workflows/ci.yml").read_text()
        setup = workflow.index("actions/setup-python@")
        venv = workflow.index('python -m venv "$RUNNER_TEMP/venv"')

        self.assertGreater(venv, setup)
        self.assertIn('echo "$RUNNER_TEMP/venv/bin" >> "$GITHUB_PATH"', workflow)
        self.assertLess(venv, workflow.index("run-check.sh all"))

    def test_workflow_permissions_are_read_only_contents(self):
        workflow = (ROOT / ".github/workflows/ci.yml").read_text()

        self.assertRegex(workflow, r"(?m)^permissions:\n  contents: read\n(?!  )")

    def test_yaml_lint_pins_yamllint_and_reuses_a_pip_cache(self):
        script = (ROOT / "scripts/ci/run-check.sh").read_text()

        self.assertRegex(script, r"pip install --quiet \"yamllint==\d+\.\d+\.\d+\"")
        self.assertIn("PIP_CACHE_DIR", script)
        self.assertIn("$RUNNER_WORKSPACE/../.pip-cache", script)

    def test_run_check_all_includes_repo_tests(self):
        script = (ROOT / "scripts/ci/run-check.sh").read_text()
        all_block = script.split("  all)\n", 1)[1]

        self.assertIn("python3 -m unittest discover -s tests", script)
        self.assertIn("  repo-tests)\n", script)
        self.assertRegex(all_block.split(";;", 1)[0], r"run_repo_tests")

    def test_fallback_expects_the_named_hosted_job_and_keeps_roles_separate(self):
        workflow = (ROOT / ".github/workflows/ci-fallback.yml").read_text()

        self.assertIn('--expected "checks"', workflow)
        self.assertIn("diff-drive-robot-gate", workflow)
        self.assertIn("diff-drive-robot-fallback", workflow)
        self.assertIn("cancel-in-progress: false", workflow)
        self.assertIn("github.event.workflow_run.head_repository.full_name", workflow)
        self.assertIn("github.event.workflow_run.triggering_actor.login", workflow)
        self.assertIn("github.repository_owner", workflow)
        self.assertIn("actions/checkout@d23441a48e516b6c34aea4fa41551a30e30af803", workflow)

    def test_reconcile_workflow_is_owner_only_and_fails_closed(self):
        workflow = (ROOT / ".github/workflows/ci-fallback-reconcile.yml").read_text()

        self.assertIn("workflow_dispatch", workflow)
        self.assertIn("check_id", workflow)
        self.assertIn("github.actor == github.repository_owner", workflow)
        self.assertIn("checks: write", workflow)
        self.assertIn("--conclusion failure", workflow)


if __name__ == "__main__":
    unittest.main()
