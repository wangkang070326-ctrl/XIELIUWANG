#!/usr/bin/env bash
set -eo pipefail

# ============================================================
# 智能医疗竞赛 SDK 安装脚本
# ============================================================
# 用法:
#   bash install.sh              # 完整安装
#   bash install.sh --skip-build # 仅拷贝文件不编译
#   bash install.sh --uninstall  # 卸载工作区
# ============================================================

WORKSPACE="/userdata/dev_ws"
SDK_SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SKIP_BUILD=false
UNINSTALL=false

for arg in "$@"; do
  case "$arg" in
    --skip-build) SKIP_BUILD=true ;;
    --uninstall)  UNINSTALL=true ;;
    --help|-h)
      echo "用法: bash install.sh [--skip-build] [--uninstall]"
      echo "  --skip-build  仅安装文件，不执行编译"
      echo "  --uninstall   删除 /userdata/dev_ws 及所有构建产物"
      exit 0
      ;;
  esac
done

# ---------- 卸载 ----------
if [[ "$UNINSTALL" == true ]]; then
  echo "==> 正在删除工作区: ${WORKSPACE}"
  if [[ -d "$WORKSPACE" ]]; then
    rm -rf "$WORKSPACE"
    echo "    卸载完成。"
  else
    echo "    工作区不存在，无需删除。"
  fi
  exit 0
fi

# ---------- 环境检查 ----------
if [[ ! -d "${SDK_SRC}/src" ]]; then
  echo "错误: 脚本同级目录下未找到 src/ 文件夹。" >&2
  exit 1
fi

if [[ ! -f "${SDK_SRC}/config/competition.yaml" ]]; then
  echo "错误: 未找到 config/competition.yaml 配置文件。" >&2
  exit 1
fi

echo "==> 智能医疗竞赛 SDK 安装程序"
echo "    SDK 源码路径 : ${SDK_SRC}"
echo "    安装目标路径 : ${WORKSPACE}"

# ---------- 准备目标目录 ----------
if [[ -d "${WORKSPACE}" ]]; then
  echo "==> 检测到已有工作区，正在清理..."
  rm -rf "${WORKSPACE}"
fi

mkdir -p "${WORKSPACE}/src"

# ---------- 拷贝文件 ----------
echo "==> 正在将 SDK 文件拷贝到 ${WORKSPACE}/src/ ..."
cp -a "${SDK_SRC}/." "${WORKSPACE}/src/"

# ---------- 安装系统依赖 ----------
echo "==> 正在安装系统依赖..."
if command -v sudo &>/dev/null; then
  sudo apt-get update
  sudo apt-get install -y zbar-tools libzbar0 libzbar-dev
else
  apt-get update
  apt-get install -y zbar-tools libzbar0 libzbar-dev
fi

# ---------- 编译构建 ----------
if [[ "$SKIP_BUILD" == true ]]; then
  echo "==> 跳过编译步骤（使用了 --skip-build 参数）"
else
  echo "==> 正在编译工作区（colcon build），请耐心等待..."
  cd "${WORKSPACE}"
  colcon build
  echo "==> 正在加载工作区环境（source install/setup.bash）"
  # shellcheck disable=SC1091
  source install/setup.bash
fi

# ---------- 安装完成 ----------
echo ""
echo "============================================================"
echo "  SDK 安装完成！"
echo ""
echo "  启动竞赛程序:"
echo "    bash ${WORKSPACE}/src/start_competition.sh"
echo ""
echo "  修改参数配置:"
echo "    vim ${WORKSPACE}/src/config/competition.yaml"
echo ""
echo "  重新编译:"
echo "    cd ${WORKSPACE} && colcon build && source install/setup.bash"
echo ""
echo "  卸载 SDK:"
echo "    bash ${SDK_SRC}/install.sh --uninstall"
echo "============================================================"
