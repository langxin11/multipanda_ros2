# 本文件只定义路径，供原生部署、构建和运行共用。
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
ws=${MULTIPANDA_WS:-"$repo/.jazzy_ws"}
ws=$(realpath -m "$ws")
if [[ $ws == "$repo" || $ws == / ]]; then
    echo "MULTIPANDA_WS 必须指向独立工作区。" >&2
    return 2
fi
deps="$ws/deps"
franka="$deps/libfranka-0.9.2"
mujoco="$deps/mujoco-3.2.0"
dq="$deps/dqrobotics-d4fd2838"
venv="$ws/venv"
