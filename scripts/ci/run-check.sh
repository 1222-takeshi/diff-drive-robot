#!/usr/bin/env bash
set -euo pipefail

MODE="${1:-}"
REPO_ROOT="$(git rev-parse --show-toplevel)"
cd "$REPO_ROOT"

# Keep pip's download cache in a repo-specific directory that survives the
# per-run $RUNNER_TEMP virtualenv being discarded (#101). On GitHub Actions
# runners, $RUNNER_WORKSPACE/../ is inside this repository's own work area
# and is not cleaned between runs.
if [[ -z "${PIP_CACHE_DIR:-}" ]]; then
  if [[ -n "${RUNNER_WORKSPACE:-}" ]]; then
    export PIP_CACHE_DIR="$RUNNER_WORKSPACE/../.pip-cache"
  else
    export PIP_CACHE_DIR="${XDG_CACHE_HOME:-$HOME/.cache}/diff-drive-robot/pip"
  fi
fi

run_yaml_lint() {
  pip install --quiet "yamllint==1.38.0"
  yamllint -d "{extends: default, rules: {line-length: {max: 120}, truthy: disable}}" hardware/ config/
}

run_structure() {
  local required_files=(
    "README.md"
    "AGENTS.md"
    "QWEN_CONTEXT.md"
    "TASKS.md"
    ".gitignore"
    "hardware/README.md"
    "hardware/bom.yaml"
    "hardware/pinmap.yaml"
    "hardware/wiring.yaml"
    "hardware/power-budget.yaml"
    "config/robot.yaml"
    "docs/architecture.md"
    "docs/safety.md"
    "docs/roadmap.md"
    "docs/open-questions.md"
  )
  local missing=0
  for f in "${required_files[@]}"; do
    if [[ ! -f "$f" ]]; then
      echo "MISSING: $f" >&2
      missing=1
    fi
  done
  if [[ $missing -ne 0 ]]; then
    echo "Structure check failed." >&2
    exit 1
  fi
  echo "Structure check passed."
}

run_base_driver_tests() {
  python3 -m unittest discover -s ros2_ws/src/ddr_base_driver/test -v
}

run_tools_tests() {
  python3 -m unittest discover -s tools/mock_pico/tests -t . -v
  python3 -m unittest discover -s tools/sim_eval -t . -v
  python3 -m unittest discover -s tools/measurement -t . -v
  python3 -m unittest discover -s tools/calib -t . -v
}

run_nav_tests() {
  python3 -m unittest discover -s ros2_ws/src/ddr_navigation/test -v
}

run_repo_tests() {
  python3 -m unittest discover -s tests -v
}

run_secrets() {
  local found=0
  if grep -r --include="*.yaml" --include="*.yml" --include="*.md" --include="*.py" --include="*.sh" \
    -l -E "(password|secret|api_key|token)\s*[:=]\s*['\"][^'\"]{8,}" . 2>/dev/null | grep -v ".git/" | grep -v "node_modules/"; then
    echo "Potential secrets detected." >&2
    found=1
  fi
  if [[ $found -ne 0 ]]; then
    exit 1
  fi
  echo "Secrets scan passed."
}

case "$MODE" in
  yaml-lint)
    run_yaml_lint
    ;;
  structure)
    run_structure
    ;;
  base-driver-tests)
    run_base_driver_tests
    ;;
  tools-tests)
    run_tools_tests
    ;;
  nav-tests)
    run_nav_tests
    ;;
  repo-tests)
    run_repo_tests
    ;;
  secrets)
    run_secrets
    ;;
  all)
    run_yaml_lint
    run_structure
    run_base_driver_tests
    run_tools_tests
    run_nav_tests
    run_repo_tests
    run_secrets
    ;;
  *)
    echo "Usage: scripts/ci/run-check.sh {yaml-lint|structure|base-driver-tests|tools-tests|nav-tests|repo-tests|secrets|all}" >&2
    exit 2
    ;;
esac
