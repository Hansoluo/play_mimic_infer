set positional-arguments

PY := "uv run python"

default:
    @just --list

# 静态检查与单元测试
ci:
    uv run ruff check src tests scripts
    uv run ruff format --check src tests scripts
    PLAY_MIMIC_INFER_ROOT=$PWD/resources PYTHONPATH=$PWD/src {{PY}} -m pytest -q tests

# 本机跑控制核测试（不连硬件）
test:
    PLAY_MIMIC_INFER_ROOT=$PWD/resources PYTHONPATH=$PWD/src {{PY}} -m pytest -q tests

# 构建 arm64 deb 与交付 ZIP
zip arch:
    @test "{{arch}}" = arm64 || (echo "only arm64" && exit 2)
    {{PY}} scripts/package.py

# 在 NX 上只读自检
check *args:
    ssh go2 'play_mimic_infer check --net eth0 {{args}}'

# 网页回放问题数据：just replay [目录]，不给目录就取 bugs/ 里最新的一份
replay dir="":
    #!/usr/bin/env bash
    set -euo pipefail
    target="${1:-$(ls -dt bugs/*/ 2>/dev/null | head -1)}"
    if [ -z "$target" ]; then echo "bugs/ 下没有可回放的数据，先拷一份运行目录进来"; exit 1; fi
    echo "回放 $target"
    py="{{PY}}"
    "$py" -c "import scipy" 2>/dev/null || py=../play_supermimic/.venv/bin/python
    PYTHONPATH="$PWD/packages/mcap-1.7.0-py3-none-any.whl:$PWD/src" \
      PLAY_MIMIC_INFER_ROOT="$PWD/resources" \
      exec "$py" -m play_mimic_infer.main replay "$target" --port 8090 --viewer auto
