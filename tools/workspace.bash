# 可从任意目录 source。Docker 保持原有工作区卷，原生默认使用仓库内的 .jazzy_ws。
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ "$repo" == /home/developer/multipanda_ws/src ]]; then
    : "${MULTIPANDA_WS:=$repo/..}"
fi
source "$repo/tools/native/paths.bash"

load_panda_workspace() {
    if [[ ! -f /opt/ros/jazzy/setup.bash || ! -f "$ws/install/local_setup.bash" ]]; then
        echo "未找到 Jazzy 或工作区 $ws/install，请先运行 ./panda setup。" >&2
        return 1
    fi
    source /opt/ros/jazzy/setup.bash
    if [[ -d "$deps" ]]; then
        source "$repo/tools/native/env.bash"
    fi
    source "$ws/install/local_setup.bash"
    if [[ -x "$venv/bin/python" ]]; then
        export VIRTUAL_ENV="$venv"
        export PATH="$venv/bin:$PATH"
    fi
}
