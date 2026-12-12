# Native GUI only. Keep VirtualGL out of the controller clients, RViz and shell.
panda_gl_renderer() {
    local info
    info=$(LC_ALL=C timeout 8 "$@" -B) || return 1
    sed -n 's/^OpenGL renderer string: //p' <<< "$info"
}

panda_hardware_renderer() {
    case "${1,,}" in
        ''|*llvmpipe*|*softpipe*|*swrast*|*software*|*swiftshader*|*lavapipe*) return 1 ;;
    esac
}

panda_prepare_vgl() {
    local root="$ws/deps/virtualgl" file=virtualgl_3.1.5_amd64.deb
    [[ -x "$root/opt/VirtualGL/bin/vglrun" ]] && return 0
    [[ $(uname -m) == x86_64 ]] || { echo '本地 VirtualGL 包仅支持 x86_64。' >&2; return 1; }
    source "$repo/tools/native/download.bash"
    download "$file" "https://github.com/VirtualGL/virtualgl/releases/download/3.1.5/$file" \
        df3f7788ce41b182a47c0d298e5cd6d2d63579522cb41825970b7726e825485e || return 1
    dpkg-deb -x "$ws/downloads/$file" "$root"
}

panda_gpu_launch() {
    local root="$ws/deps/virtualgl"
    local bin="$root/opt/VirtualGL/bin" renderer prefix probe
    if [[ -z ${DISPLAY:-} ]]; then
        echo "GPU 窗口需要在图形会话内运行，请检查 DISPLAY。" >&2
        return 1
    fi
    probe=$(command -v glxinfo || true)
    if [[ -z $probe ]]; then
        panda_prepare_vgl || return 1
        probe="$bin/glxinfo"
    fi
    renderer=$(panda_gl_renderer "$probe") || return 1
    if panda_hardware_renderer "$renderer"; then
        echo "MuJoCo GPU (GLX): $renderer"
        return 0
    fi

    panda_prepare_vgl || return 1
    local -a vgl=("$bin/vglrun" -ld "$root/usr/lib" -d egl -c proxy)
    renderer=$(panda_gl_renderer "${vgl[@]}" "$bin/glxinfo") || return 1
    if ! panda_hardware_renderer "$renderer"; then
        echo "未检测到硬件渲染 ($renderer)，请检查 /dev/dri/renderD* 读写权限。" >&2
        return 1
    fi
    echo "MuJoCo GPU (VirtualGL EGL): $renderer"
    prefix=$(python3 -c 'import shlex,sys; print(shlex.join(sys.argv[1:]))' "${vgl[@]}") || return 1
    launch_opts=(--launch-prefix "$prefix" --launch-prefix-filter '^mujoco_node$')
}
