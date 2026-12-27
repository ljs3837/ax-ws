#!/usr/bin/env bash
# WSL ROS Python과 Windows venv를 분리한 파일별 회귀 실행기.
set -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TEST_TIMEOUT_S="${AX_TEST_TIMEOUT_S:-180}"
DOMAIN_BASE="${ROS_DOMAIN_ID:-20}"
if [[ ! "$DOMAIN_BASE" =~ ^(0|[1-9][0-9]?|10[01])$ ]]; then
  echo "Choose a ROS_DOMAIN_ID between 0 and 101 for the isolated Linux test suite" >&2
  exit 2
fi
RESULT_DIR="${AX_REGRESSION_RESULT_DIR:-/tmp/ax_clean_regression}"
mkdir -p "$RESULT_DIR"

# ROS 실행 파일과 시스템 Python만 PATH에 남겨 Windows Python 혼입을 막는다.
export PATH="/opt/ros/jazzy/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
unset CMAKE_PREFIX_PATH AMENT_PREFIX_PATH PYTHONPATH PYTHONHOME
unset CPATH CPLUS_INCLUDE_PATH C_INCLUDE_PATH LIBRARY_PATH
export PYTHONNOUSERSITE=1

source /opt/ros/jazzy/setup.bash
if [[ -f "$ROOT/install_nosym/setup.bash" ]]; then
  source "$ROOT/install_nosym/setup.bash"
else
  echo "install_nosym/setup.bash is missing; run a clean ROS build first" >&2
  exit 2
fi
cd "$ROOT"

# A4 실행 파일은 시스템 설치 경로가 아니라 이번 검증 빌드의 결과를 사용한다.
if [[ -x "$ROOT/install_nosym/ax_safety/lib/ax_safety/a4_safety_gate" ]]; then
  export AX_GATE_BIN="$ROOT/install_nosym/ax_safety/lib/ax_safety/a4_safety_gate"
fi
if [[ -x "$ROOT/install_nosym/ax_safety/lib/ax_safety/a4_protected_arm_server" ]]; then
  export AX_PROTECTED_ARM_BIN="$ROOT/install_nosym/ax_safety/lib/ax_safety/a4_protected_arm_server"
fi

# 실행 경로와 NumPy 경로를 런타임에서 확인한다. 이 검사가 실패하면 시험을 시작하지 않는다.
/usr/bin/python3 - <<'PY'
import pathlib
import sys

assert sys.executable == "/usr/bin/python3", sys.executable
assert all(".venv" not in entry.replace("\\", "/") for entry in sys.path), sys.path
import numpy

numpy_path = pathlib.Path(numpy.__file__).as_posix()
assert numpy_path.startswith("/usr/lib/") or numpy_path.startswith("/usr/local/lib/"), numpy_path
print(f"ROS_PYTHON={sys.executable}")
print(f"NUMPY={numpy_path}")
PY

mapfile -t TESTS < <(find tools/tests -maxdepth 1 -type f -name 'test_*.py' -printf '%p\n' | sort)
passed=0
failed=0
errors=0
timeouts=0
index=0
: > "$RESULT_DIR/summary.tsv"

for test_file in "${TESTS[@]}"; do
  index=$((index + 1))
  # 파일 수가 늘어도 Linux 임시 포트 범위에 들어가거나 DDS domain 상한을 넘지 않는다.
  domain=$(((DOMAIN_BASE + index) % 102))
  name="$(basename "$test_file" .py)"
  output="$RESULT_DIR/${name}.log"
  test_timeout_s="$TEST_TIMEOUT_S"
  # A4/B4 sim-clock fixture는 43개 격리 사례를 순차 실행하므로 기본 제한보다 긴 전용 상한을 둔다.
  if [[ "$name" == "test_a4_b4_sim_clock_params_ros" && "$test_timeout_s" -lt 240 ]]; then
    test_timeout_s=240
  fi
  # B2의 독립 ROS 프로세스 25개를 차례로 시작하고 종료하는 전체 파일의 상한이다.
  if [[ "$name" == "test_localization_supervisor" && "$test_timeout_s" -lt 420 ]]; then
    test_timeout_s=420
  fi
  echo "[$index/${#TESTS[@]}] $test_file (ROS_DOMAIN_ID=$domain, timeout=${test_timeout_s}s)"
  ROS_DOMAIN_ID="$domain" timeout --signal=KILL "${test_timeout_s}s" \
    /usr/bin/python3 -m pytest -q "$test_file" >"$output" 2>&1
  status=$?
  if [[ $status -eq 0 ]]; then
    passed=$((passed + 1))
    result=PASS
  elif [[ $status -eq 124 || $status -eq 137 ]]; then
    timeouts=$((timeouts + 1))
    result=TIMEOUT
  else
    failed=$((failed + 1))
    if grep -q '^ERROR' "$output" || grep -q 'ERROR collecting' "$output"; then
      errors=$((errors + 1))
      result=ERROR
    else
      result=FAIL
    fi
  fi
  printf '%s\t%s\t%s\n' "$result" "$test_file" "$output" >> "$RESULT_DIR/summary.tsv"
done

echo "Summary: pass=$passed fail=$failed error=$errors timeout=$timeouts total=${#TESTS[@]}"
[[ $failed -eq 0 && $timeouts -eq 0 ]]
