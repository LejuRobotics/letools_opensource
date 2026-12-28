#!/usr/bin/env bash
# 推送前运行自动化测试。内部仓额外包含 tests_internal/，按pytest.ini只运行默认测试。
# 保持迁移前的本地检查范围。SDK管理器测试由CI按用例筛选。
# 部分离线测试仍需导入 ROS 模块，请先加载本机 ROS 环境。
#
#     source /opt/ros/noetic/setup.bash
#     bash scripts/pre_push_tests.sh
set -euo pipefail

REPO_ROOT="$(git rev-parse --show-toplevel)"
cd "$REPO_ROOT"

if ! command -v python3 >/dev/null 2>&1; then
  echo "pre-push: 找不到 python3，跳过单测门禁" >&2
  exit 0
fi

# 仓库没有 pytest.ini 时静默放行（本脚本按 LeTools 布局写的，不适用于别的仓库）
[ -f pytest.ini ] || exit 0

test_dirs=(tests)
if [[ -d tests_internal ]]; then
  test_dirs+=(tests_internal)
fi

echo "pre-push: 运行 ${test_dirs[*]} 下的自动化测试..."
if python3 -m pytest "${test_dirs[@]}" \
    --ignore=tests/automated/adapters/sdk_manager \
    -q; then
  exit 0
fi

echo "" >&2
echo "pre-push: 单测不过，推送已中止（--no-verify 可跳过，CI 仍会拦）。" >&2
exit 1
