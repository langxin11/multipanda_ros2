# Pixi runs this after the RoboStack and compiler activation hooks.
# With --clean-env Pixi omits even the host's Bash, Git and coreutils.
if ! command -v bash >/dev/null; then
    export PATH="$PATH:/usr/bin:/bin"
fi
export MULTIPANDA_PIXI="$CONDA_PREFIX"
export MULTIPANDA_WS="$PIXI_PROJECT_ROOT/.pixi_ws"
export ROS_HOME="$MULTIPANDA_WS/ros_home"
export ROS_LOG_DIR="$MULTIPANDA_WS/roslogs"
export PYTHONNOUSERSITE=1
export CCACHE_DIR="$MULTIPANDA_WS/ccache"
activate_panda_pixi() {
    local repo ws deps franka mujoco dq venv shell_name=bash
    if [[ -n ${ZSH_VERSION:-} ]]; then shell_name=zsh; fi
    source "$PIXI_PROJECT_ROOT/tools/env/workspace.bash"
    load_pixi_underlay
    if [[ -f "$ws/install/local_setup.$shell_name" ]]; then
        source "$ws/install/local_setup.$shell_name"
    fi
}
activate_panda_pixi
unset -f activate_panda_pixi
