#!/usr/bin/env bash
# 安装 play_mimic_infer deb。保留 /etc/play_mimic_infer 现场配置，不启停平台服务。
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEB="$(ls -1 "${HERE}"/play_mimic_infer_*_arm64.deb | head -1)"

if [ "$(dpkg --print-architecture)" != "arm64" ]; then
  echo "错误：此包用于 arm64（Go2 NX），当前为 $(dpkg --print-architecture)" >&2
  exit 2
fi

echo "安装 ${DEB}"
sudo dpkg -i "${DEB}"

PY="${PLAY_MIMIC_INFER_PYTHON:-/home/unitree/miniconda3/envs/pmi/bin/python}"
if [ -x "${PY}" ]; then
  echo "安装随包 wheel 到 ${PY}"
  "${PY}" -m pip install --no-index --no-deps --force-reinstall \
    /opt/play_mimic_infer/wheels/*.whl
else
  echo "未找到 ${PY}；请用目标解释器执行："
  echo "  <python3.12> -m pip install --no-index --no-deps /opt/play_mimic_infer/wheels/*.whl"
fi

echo
echo "安装完成。下一步："
echo "  play_mimic_infer --version"
echo "  play_mimic_infer check --net eth0      # 只读自检，不使能电机"
