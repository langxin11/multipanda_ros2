# Bash 子进程中为 CMake 和运行时选择同一套本地依赖。
source "$(dirname -- "${BASH_SOURCE[0]}")/paths.bash"
export MUJOCO_DIR="$mujoco"
export CMAKE_PREFIX_PATH="$franka:$mujoco:$dq${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$franka/lib:$mujoco/lib:$dq/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
