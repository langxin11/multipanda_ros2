# 下载和读取缓存时都校验内容。校验失败时保留旧文件供检查。
download() {
    local file="$ws/downloads/$1" url=$2 digest=$3
    mkdir -p "$ws/downloads"
    if [[ ! -f "$file" ]]; then
        curl -fSL --retry 3 --connect-timeout 20 "$url" -o "$file.part"
        echo "$digest  $file.part" | sha256sum --check
        mv "$file.part" "$file"
    fi
    echo "$digest  $file" | sha256sum --check
}
