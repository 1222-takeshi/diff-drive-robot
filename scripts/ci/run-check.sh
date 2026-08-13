#!/usr/bin/env bash
set -euo pipefail

MODE="${1:-}"
REPO_ROOT="$(git rev-parse --show-toplevel)"
cd "$REPO_ROOT"

run_yaml_lint() {
  pip install --quiet yamllint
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

run_ros2_smoke() {
  local compose_file="docker/docker-compose.yml"

  docker compose -f "$compose_file" down --remove-orphans >/dev/null 2>&1 || true
  if ! docker compose -f "$compose_file" build; then
    return 1
  fi
  if ! docker compose -f "$compose_file" up -d; then
    docker compose -f "$compose_file" down --remove-orphans >/dev/null 2>&1 || true
    return 1
  fi

  local status=0
  docker exec ddr-ros2 bash -lc '
    source /opt/ros/jazzy/setup.bash
    source /ros2_ws/install/setup.bash
    set -euo pipefail
    ros2 launch ddr_bringup robot.launch.py >/tmp/launch.log 2>&1 &
    launch_pid=$!
    ready=0
    for i in $(seq 1 15); do
      if ros2 node list 2>/dev/null | grep -q /base_driver; then
        ready=1
        break
      fi
      sleep 1
    done
    if [ "$ready" -ne 1 ]; then
      cat /tmp/launch.log
      kill "$launch_pid" 2>/dev/null || true
      wait "$launch_pid" 2>/dev/null || true
      exit 1
    fi
    ros2 param get /base_driver tcp_host | grep -F "host.docker.internal"
    ros2 param get /base_driver tcp_port | grep -F "9000"
    kill "$launch_pid" 2>/dev/null || true
    wait "$launch_pid" 2>/dev/null || true
  ' || status=$?

  docker compose -f "$compose_file" down --remove-orphans >/dev/null 2>&1 || true
  return "$status"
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
  ros2-smoke)
    run_ros2_smoke
    ;;
  secrets)
    run_secrets
    ;;
  all)
    run_yaml_lint
    run_structure
    run_base_driver_tests
    run_ros2_smoke
    run_secrets
    ;;
  *)
    echo "Usage: scripts/ci/run-check.sh {yaml-lint|structure|base-driver-tests|ros2-smoke|secrets|all}" >&2
    exit 2
    ;;
esac
