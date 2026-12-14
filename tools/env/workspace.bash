# 工作区路径、本地依赖与环境加载；可从任意目录 source。
# Docker 保持原有工作区卷，原生默认使用仓库内的 .jazzy_ws。
if [[ -n ${ZSH_VERSION:-} ]]; then
    repo=$PIXI_PROJECT_ROOT
else
    repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
fi
if [[ -z ${MULTIPANDA_WS:-} ]]; then
    if [[ "$repo" == /home/developer/multipanda_ws/src ]]; then
        ws=$(dirname "$repo")
    else
        ws="$repo/.jazzy_ws"
    fi
else
    ws="$MULTIPANDA_WS"
fi
ws=$(realpath -m "$ws")
if [[ $ws == "$repo" || $ws == / ]]; then
    echo "MULTIPANDA_WS 必须指向独立工作区。" >&2
    return 2
fi
deps="$ws/deps"
franka="$deps/libfranka-0.9.2"
mujoco="$deps/mujoco-4.1.0"
dq="$deps/dqrobotics-d4fd2838"
venv="$ws/venv"
if [[ -n ${MULTIPANDA_PIXI:-} ]]; then
    franka="$MULTIPANDA_PIXI"
fi

load_native_deps() {
    export MUJOCO_DIR="$mujoco"
    export CMAKE_PREFIX_PATH="$franka:$mujoco:$dq${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
    export LD_LIBRARY_PATH="$franka/lib:$mujoco/lib:$dq/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
}

load_pixi_underlay() {
    # Discard previously sourced ROS installations, including an older overlay.
    unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONHOME PYTHONPATH LD_LIBRARY_PATH
    if [[ -n ${ZSH_VERSION:-} ]]; then
        source "$MULTIPANDA_PIXI/setup.zsh"
    else
        source "$MULTIPANDA_PIXI/setup.bash"
    fi
    load_native_deps
}

load_panda_workspace() {
    if [[ -n ${MULTIPANDA_PIXI:-} ]]; then
        if [[ ! -f "$ws/install/local_setup.bash" ]]; then
            echo "请先运行 pixi run build。" >&2
            return 1
        fi
        if [[ :${COLCON_PREFIX_PATH:-}: != *":$ws/install:"* ]]; then
            source "$ws/install/local_setup.bash"
        fi
        return 0
    fi
    if [[ ! -f /opt/ros/jazzy/setup.bash || ! -f "$ws/install/local_setup.bash" ]]; then
        echo "未找到 Jazzy 或工作区 $ws/install，请先运行 ./panda setup。" >&2
        return 1
    fi
    source /opt/ros/jazzy/setup.bash
    if [[ -d "$deps" ]]; then
        load_native_deps
    fi
    source "$ws/install/local_setup.bash"
    if [[ -d "$venv/bin" ]]; then
        export PATH="$venv/bin:$PATH"
    fi
}
