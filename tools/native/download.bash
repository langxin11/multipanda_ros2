# 只在 SHA-256 校验通过后替换缓存。中断后再次 setup 会尝试续传。
download() {
    local file="$ws/downloads/$1" url=$2 digest=$3
    local part="$file.part"
    local -a fetch=(curl -fSL --retry 3 --connect-timeout 20 "$url" -o "$part")
    mkdir -p "$ws/downloads"
    if [[ -f $file ]] && echo "$digest  $file" | sha256sum --check --status; then
        echo "复用已校验的 $1"
        return 0
    fi
    if [[ -s $part ]]; then
        echo "尝试续传 $1"
        # 某些服务器不支持 Range，保留完整下载的回退路径。
        if ! echo "$digest  $part" | sha256sum --check --status; then
            "${fetch[@]}" --continue-at - || echo "无法续传 $1，尝试完整下载。" >&2
        fi
    fi
    if [[ ! -f $part ]] || ! echo "$digest  $part" | sha256sum --check --status; then
        "${fetch[@]}" || return 1
        if ! echo "$digest  $part" | sha256sum --check; then
            echo "文件校验失败，未使用 $part。请检查网络或上游版本。" >&2
            return 1
        fi
    fi
    mv -- "$part" "$file"
}
