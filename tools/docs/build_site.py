"""从仓库单一事实来源构建或本地预览 MkDocs Material 文档网站。"""

from __future__ import annotations

import argparse
import functools
import http.server
import os
import posixpath
import re
import shutil
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DOCS_TOOL_DIR = Path(__file__).resolve().parent
MKDOCS_CONFIG = DOCS_TOOL_DIR / "mkdocs.yml"
STAGING_ROOT = ROOT / ".docs_site"
SRC_DIR = STAGING_ROOT / "src"
SITE_DIR = STAGING_ROOT / "site"

DEFAULT_REPO_URL = "https://github.com/langxin11/multipanda_ros2"
DEFAULT_BRANCH = "jazzy"
DEFAULT_AUTO_PORT_START = 8080

# 仓库源文件 -> MkDocs 站点源文件路径（保持零重复维护）
PAGE_MAP: dict[str, str] = {
    "README.zh-CN.md": "index.md",
    "README.md": "en.md",
    "CHANGELOG.md": "changelog.md",
    "docs/guides/installation.md": "guides/installation.md",
    "docs/guides/real-robot.md": "guides/real-robot.md",
    "docs/guides/real-tactile-panda.md": "guides/real-tactile-panda.md",
    "docs/guides/experiments.md": "guides/experiments.md",
    "docs/guides/fallback-environments.md": "guides/fallback-environments.md",
    "packages/franka_learning_demos/README.md": "tutorials/circle-demo.md",
    "packages/franka_example_controllers/README.md": "tutorials/custom-controllers.md",
    "packages/franka_multi_mode_controller/panda_motion_generators/README.md": (
        "tutorials/motion-generators.md"
    ),
    "docs/main.md": "architecture/index.md",
    "docs/chapters/franka_bringup.md": "architecture/franka-bringup.md",
    "docs/chapters/franka_description.md": "architecture/franka-description.md",
    "docs/chapters/franka_hardware.md": "architecture/franka-hardware.md",
    "docs/chapters/franka_multi_mode_controller.md": (
        "architecture/franka-multi-mode-controller.md"
    ),
    "docs/chapters/garmi.md": "architecture/garmi.md",
    "docs/validation/README.md": "validation/index.md",
}

HERO_BLOCK = """<div class="mp-actions">
  <a class="md-button md-button--primary" href="guides/installation/">安装与环境配置</a>
  <a class="md-button" href="tutorials/circle-demo/">画圆演示</a>
  <a class="md-button" href="guides/real-robot/">真机安全指南</a>
  <a class="md-button" href="guides/real-tactile-panda/">触觉夹爪 + D435i</a>
  <a class="md-button" href="validation/">验证基线</a>
</div>

<div class="mp-hero">
  <figure>
    <img src="assets/images/single_sim.png" alt="单臂 Panda MuJoCo 仿真" />
    <figcaption>单臂 Franka Panda MuJoCo 仿真与 MoveIt 2 规划</figcaption>
  </figure>
  <figure>
    <img src="assets/images/dual_sim.png" alt="双臂 Panda MuJoCo 仿真" />
    <figcaption>双臂协同多模式控制（MMC）与碰撞同步场景</figcaption>
  </figure>
</div>
"""

MATHJAX_JS = """window.MathJax = {
  tex: {
    inlineMath: [["\\\\(", "\\\\)"]],
    displayMath: [["\\\\[", "\\\\]"]],
    processEscapes: true,
    processEnvironments: true
  },
  options: {
    ignoreHtmlClass: ".*|",
    processHtmlClass: "arithmatex"
  }
};
document$.subscribe(() => {
  if (window.MathJax && window.MathJax.typesetPromise) {
    MathJax.startup.output.clearCache();
    MathJax.typesetClear();
    MathJax.texReset();
    MathJax.typesetPromise();
  }
});
"""

LIVE_RELOAD_JS = """
(() => {
  let lastId = null;
  const poll = async () => {
    try {
      const res = await fetch("/assets/build-id.txt?t=" + Date.now(), { cache: "no-store" });
      if (res.ok) {
        const id = (await res.text()).trim();
        if (lastId && id && id !== lastId) {
          window.location.reload();
          return;
        }
        lastId = id;
      }
    } catch (_) {}
  };
  poll();
  setInterval(poll, 1200);
})();
"""

ALERT_RE = re.compile(r"^>\s*\[!(NOTE|TIP|IMPORTANT|WARNING|CAUTION)\]\s*$")
LINK_RE = re.compile(r"(!?\[[^\]]*\])\(([^)\s]+)([^)]*)\)")
IMG_SRC_RE = re.compile(r'(<img\b[^>]*\bsrc=")([^"]+)(")')
HEADING_RE = re.compile(r"^(#{1,6})\s+(.*)$")
LIST_ITEM_RE = re.compile(r"^\s*(?:[-*+]|\d+\.)\s+")


def github_slug(heading: str) -> str:
    """与 GitHub 和 tools/tests/test_docs.py 一致的标题锚点规则。"""
    text = heading.strip().lower()
    text = re.sub(r"[`*_]", "", text)
    text = re.sub(r"[^\w\s\-\u4e00-\u9fff]", "", text)
    return re.sub(r"\s+", "-", text)


def pymdownx_lower_slug(heading: str) -> str:
    """近似 pymdownx.slugs.slugify(case='lower') 的锚点规则，用于重映射跨页锚点。"""
    text = heading.strip().lower()
    text = re.sub(r"[`*_]", "", text)
    text = re.sub(r"[^\w\s\-\u4e00-\u9fff]", "", text)
    return re.sub(r"[\s_]+", "-", text).strip("-")


def build_anchor_map(md_text: str) -> dict[str, str]:
    """构建 GitHub 锚点 -> MkDocs 锚点映射表，兼容标点或中文括号差异。"""
    mapping: dict[str, str] = {}
    gh_counts: dict[str, int] = {}
    mk_counts: dict[str, int] = {}
    in_fence = False
    for line in md_text.splitlines():
        if line.lstrip().startswith("```"):
            in_fence = not in_fence
            continue
        if in_fence:
            continue
        match = HEADING_RE.match(line)
        if not match:
            continue
        title = match.group(2)
        gh_base = github_slug(title)
        gh_idx = gh_counts.get(gh_base, 0)
        gh_counts[gh_base] = gh_idx + 1
        gh_slug = gh_base if gh_idx == 0 else f"{gh_base}-{gh_idx}"

        mk_base = pymdownx_lower_slug(title)
        mk_idx = mk_counts.get(mk_base, 0)
        mk_counts[mk_base] = mk_idx + 1
        mk_slug = mk_base if mk_idx == 0 else f"{mk_base}-{mk_idx}"
        mapping[gh_slug] = mk_slug
    return mapping


def normalize_tight_lists(text: str) -> str:
    """在 GFM 紧凑列表前补空行，避免 Python-Markdown 将列表折叠进前一段落。"""
    lines = text.splitlines()
    out: list[str] = []
    in_fence = False
    for line in lines:
        if line.lstrip().startswith("```"):
            in_fence = not in_fence
            out.append(line)
            continue
        if not in_fence and out and LIST_ITEM_RE.match(line):
            prev = out[-1]
            if (
                prev.strip()
                and not LIST_ITEM_RE.match(prev)
                and not prev.lstrip().startswith(("#", ">", "|", "<", "!!!"))
                and not prev.startswith(("  ", "\t"))
            ):
                out.append("")
        out.append(line)
    return "\n".join(out) + "\n"


def convert_github_alerts(text: str) -> str:
    """将 GitHub 风格 > [!NOTE] 提示块转为 MkDocs Material admonition 语法。"""
    lines = text.splitlines()
    out: list[str] = []
    i = 0
    in_fence = False
    kind_map = {
        "NOTE": "note",
        "TIP": "tip",
        "IMPORTANT": "important",
        "WARNING": "warning",
        "CAUTION": "danger",
    }
    while i < len(lines):
        line = lines[i]
        if line.lstrip().startswith("```"):
            in_fence = not in_fence
            out.append(line)
            i += 1
            continue
        if not in_fence:
            match = ALERT_RE.match(line)
            if match:
                kind = kind_map[match.group(1)]
                out.append(f"!!! {kind}")
                i += 1
                while i < len(lines) and lines[i].startswith(">"):
                    body = lines[i][1:].removeprefix(" ")
                    out.append(f"    {body}" if body else "")
                    i += 1
                out.append("")
                continue
        out.append(line)
        i += 1
    return "\n".join(out) + "\n"


def rewrite_target(
    raw_target: str,
    src_file: Path,
    dest_rel: str,
    asset_map: dict[str, str],
    anchor_maps: dict[str, dict[str, str]],
    repo_url: str,
    branch: str,
) -> str:
    """把仓库相对路径改写为站点内部相对路径或 GitHub 源码链接。"""
    if raw_target.startswith(("http://", "https://", "mailto:")):
        return raw_target

    path_part, sep, anchor = raw_target.partition("#")
    if not path_part:
        src_rel = src_file.relative_to(ROOT).as_posix()
        mapped_anchor = anchor_maps.get(src_rel, {}).get(anchor, anchor)
        return f"#{mapped_anchor}"

    resolved = (src_file.parent / path_part).resolve()
    try:
        repo_rel = resolved.relative_to(ROOT).as_posix()
    except ValueError:
        return raw_target

    dest_parent = posixpath.dirname(dest_rel) or "."
    if repo_rel in PAGE_MAP:
        target_dest = PAGE_MAP[repo_rel]
        rel_link = posixpath.relpath(target_dest, dest_parent)
        if sep and anchor:
            mapped_anchor = anchor_maps.get(repo_rel, {}).get(anchor, anchor)
            return f"{rel_link}#{mapped_anchor}"
        return rel_link

    if repo_rel in asset_map:
        return posixpath.relpath(asset_map[repo_rel], dest_parent)

    kind = "tree" if resolved.is_dir() else "blob"
    url = f"{repo_url.rstrip('/')}/{kind}/{branch}/{repo_rel}"
    return f"{url}#{anchor}" if (sep and anchor) else url


def rewrite_markdown_links(
    text: str,
    src_file: Path,
    dest_rel: str,
    asset_map: dict[str, str],
    anchor_maps: dict[str, dict[str, str]],
    repo_url: str,
    branch: str,
) -> str:
    """在非代码块区域重写 Markdown 链接和 <img> 标签路径。"""
    out: list[str] = []
    in_fence = False
    for line in text.splitlines():
        if line.lstrip().startswith("```"):
            in_fence = not in_fence
            out.append(line)
            continue
        if in_fence:
            out.append(line)
            continue

        # 保护行内代码不被链接正则误改写
        parts = line.split("`")
        for idx in range(0, len(parts), 2):
            seg = parts[idx]
            seg = LINK_RE.sub(
                lambda m: (
                    f"{m.group(1)}("
                    f"{rewrite_target(m.group(2), src_file, dest_rel, asset_map, anchor_maps, repo_url, branch)}"
                    f"{m.group(3)})"
                ),
                seg,
            )
            seg = IMG_SRC_RE.sub(
                lambda m: (
                    f"{m.group(1)}"
                    f"{rewrite_target(m.group(2), src_file, dest_rel, asset_map, anchor_maps, repo_url, branch)}"
                    f"{m.group(3)}"
                ),
                seg,
            )
            parts[idx] = seg
        out.append("`".join(parts))
    return "\n".join(out) + "\n"


def stage_site_sources(
    repo_url: str = DEFAULT_REPO_URL,
    branch: str = DEFAULT_BRANCH,
    *,
    live_reload: bool = False,
) -> Path:
    """将仓库 Markdown 文档和静态资源同步到 .docs_site/src。"""
    if SRC_DIR.exists():
        shutil.rmtree(SRC_DIR)
    SRC_DIR.mkdir(parents=True, exist_ok=True)

    asset_map: dict[str, str] = {}

    images_dest = SRC_DIR / "assets/images"
    images_dest.mkdir(parents=True, exist_ok=True)
    for img in sorted((ROOT / "docs/images").glob("*")):
        if img.is_file():
            shutil.copy2(img, images_dest / img.name)
            asset_map[img.relative_to(ROOT).as_posix()] = f"assets/images/{img.name}"

    val_dest = SRC_DIR / "validation"
    val_dest.mkdir(parents=True, exist_ok=True)
    for item in sorted((ROOT / "docs/validation").glob("*.json")):
        shutil.copy2(item, val_dest / item.name)
        asset_map[item.relative_to(ROOT).as_posix()] = f"validation/{item.name}"

    shutil.copy2(DOCS_TOOL_DIR / "extra.css", SRC_DIR / "assets/extra.css")
    js_content = MATHJAX_JS + (LIVE_RELOAD_JS if live_reload else "")
    (SRC_DIR / "assets/mathjax.js").write_text(js_content, encoding="utf-8")
    if live_reload:
        (SRC_DIR / "assets/build-id.txt").write_text(str(time.time_ns()), encoding="utf-8")

    raw_texts: dict[str, str] = {}
    anchor_maps: dict[str, dict[str, str]] = {}
    for src_rel in PAGE_MAP:
        src_path = ROOT / src_rel
        raw = src_path.read_text(encoding="utf-8")
        raw_texts[src_rel] = raw
        anchor_maps[src_rel] = build_anchor_map(raw)

    for src_rel, dest_rel in PAGE_MAP.items():
        src_path = ROOT / src_rel
        content = raw_texts[src_rel]
        content = convert_github_alerts(content)
        content = normalize_tight_lists(content)
        content = rewrite_markdown_links(
            content, src_path, dest_rel, asset_map, anchor_maps, repo_url, branch
        )
        if dest_rel == "index.md":
            lines = content.splitlines()
            if lines and lines[0].startswith("# "):
                content = "\n".join([lines[0], "", HERO_BLOCK, *lines[1:]]) + "\n"
        dest_path = SRC_DIR / dest_rel
        dest_path.parent.mkdir(parents=True, exist_ok=True)
        dest_path.write_text(content, encoding="utf-8")

    return SRC_DIR


def mkdocs_cmd(*args: str) -> list[str]:
    """返回通过 uvx 运行 MkDocs Material 的命令列表。"""
    uvx = shutil.which("uvx")
    if uvx:
        return [
            uvx,
            "--with",
            "mkdocs-material>=9.6,<10",
            "--with",
            "pymdown-extensions",
            "mkdocs",
            *args,
            "-f",
            str(MKDOCS_CONFIG),
        ]
    mkdocs = shutil.which("mkdocs")
    if mkdocs:
        return [mkdocs, *args, "-f", str(MKDOCS_CONFIG)]
    raise RuntimeError("未找到 uvx 或 mkdocs，无法构建文档网站。")


def run_build(
    *,
    repo_url: str,
    branch: str,
    strict: bool,
    live_reload: bool = False,
    quiet: bool = False,
) -> float:
    """同步源文件并执行 MkDocs 构建，返回构建耗时（秒）。"""
    t0 = time.monotonic()
    stage_site_sources(repo_url=repo_url, branch=branch, live_reload=live_reload)
    env = os.environ.copy()
    env.setdefault("NO_MKDOCS_2_WARNING", "1")
    cmd = mkdocs_cmd(
        "build",
        *(["--strict"] if strict else []),
        *(["--quiet"] if quiet else []),
    )
    subprocess.run(cmd, cwd=ROOT, env=env, check=True)
    return time.monotonic() - t0


def find_free_port(
    host: str,
    preferred_port: int,
    *,
    strict_port: bool = False,
    max_attempts: int = 100,
) -> int:
    """查找可用监听端口。preferred_port=0 时从 8080 起自动顺延。"""
    start = DEFAULT_AUTO_PORT_START if preferred_port == 0 else preferred_port
    attempts = 1 if (strict_port and preferred_port != 0) else max_attempts
    for port in range(start, start + attempts):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                sock.bind((host, port))
            except OSError:
                continue
            return port
    raise OSError(f"无法在 {host} 绑定端口（已尝试 {start}..{start + attempts - 1}）")


def discover_host_ipv4s() -> list[tuple[str, str]]:
    """探测本机非回环 IPv4 地址，返回 (接口名, IP) 列表，方便远程访问提示。"""
    results: list[tuple[str, str]] = []
    ip_bin = shutil.which("ip")
    if ip_bin:
        proc = subprocess.run(
            [ip_bin, "-br", "-4", "addr", "show"],
            capture_output=True,
            text=True,
            check=False,
        )
        if proc.returncode == 0:
            for line in proc.stdout.splitlines():
                parts = line.split()
                if len(parts) < 3:
                    continue
                iface, state, *addrs = parts
                if iface == "lo" or state == "DOWN":
                    continue
                for cidr in addrs:
                    ip_addr = cidr.split("/", 1)[0]
                    if not ip_addr.startswith("127."):
                        results.append((iface, ip_addr))
    if not results:
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.connect(("8.8.8.8", 80))
                ip_addr = sock.getsockname()[0]
                if ip_addr and not ip_addr.startswith("127."):
                    results.append(("lan", ip_addr))
        except OSError:
            pass
    return results


def watch_inputs_snapshot() -> dict[Path, int]:
    """收集影响文档网站的所有源文件时间戳，用于轻量热重载。"""
    watched: list[Path] = [
        DOCS_TOOL_DIR / "mkdocs.yml",
        DOCS_TOOL_DIR / "extra.css",
        *(ROOT / rel for rel in PAGE_MAP),
        *(p for p in (ROOT / "docs/images").glob("*") if p.is_file()),
        *(ROOT / "docs/validation").glob("*.json"),
    ]
    snap: dict[Path, int] = {}
    for path in watched:
        try:
            snap[path] = path.stat().st_mtime_ns
        except FileNotFoundError:
            continue
    return snap


def start_watch_thread(
    *,
    repo_url: str,
    branch: str,
    strict: bool,
    stop_event: threading.Event,
) -> threading.Thread:
    """后台监听文档变动并自动增量重建，配合浏览器自动刷新。"""
    initial = watch_inputs_snapshot()

    def _loop() -> None:
        last = initial
        while not stop_event.wait(1.0):
            current = watch_inputs_snapshot()
            if current == last:
                continue
            last = current
            try:
                elapsed = run_build(
                    repo_url=repo_url,
                    branch=branch,
                    strict=strict,
                    live_reload=True,
                    quiet=True,
                )
                print(f"Rebuilt in {elapsed:.2f}s", flush=True)
            except Exception as exc:  # noqa: BLE001
                print(f"Rebuild failed: {exc}", file=sys.stderr, flush=True)

    thread = threading.Thread(target=_loop, name="docs-watcher", daemon=True)
    thread.start()
    return thread


class _QuietHandler(http.server.SimpleHTTPRequestHandler):
    def log_message(self, format: str, *args: object) -> None:
        return


class _ReusableThreadingServer(http.server.ThreadingHTTPServer):
    allow_reuse_address = True


def print_access_banner(host: str, port: int, *, elapsed: float | None = None) -> None:
    """按常见开发服务器规范输出简洁对齐的访问地址。"""
    entries: list[tuple[str, str]] = [("Local:", f"http://localhost:{port}/")]
    if host in ("0.0.0.0", ""):
        for _, ip_addr in discover_host_ipv4s():
            entries.append(("Network:", f"http://{ip_addr}:{port}/"))
    width = max(len(label) for label, _ in entries)
    header = f"Docs ready in {elapsed:.2f}s" if elapsed is not None else "Docs ready"
    print(f"\n{header}\n", flush=True)
    for label, url in entries:
        print(f"  {label:<{width}}  {url}", flush=True)
    print(flush=True)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="构建或预览 multipanda_ros2 文档网站")
    parser.add_argument(
        "action",
        choices=("stage", "build", "serve"),
        default="build",
        nargs="?",
        help="stage 仅生成中间源；build 构建静态站点；serve 启动本地/远程预览服务",
    )
    parser.add_argument(
        "--host",
        default="0.0.0.0",
        help="serve 监听地址（默认 0.0.0.0，与 --private 互斥）",
    )
    parser.add_argument(
        "--private",
        action="store_true",
        help="仅监听 127.0.0.1（不对外暴露）",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=0,
        help="serve 端口；默认 0 表示从 8080 起自动选择空闲端口",
    )
    parser.add_argument(
        "--strict-port",
        action="store_true",
        help="指定端口被占用时直接退出，不自动顺延",
    )
    parser.add_argument(
        "--no-watch",
        action="store_true",
        help="serve 模式下关闭源文件热重载监听",
    )
    parser.add_argument("--strict", action="store_true", help="构建时启用 MkDocs strict 检查")
    parser.add_argument("--verbose", action="store_true", help="输出 MkDocs 详细构建日志")
    parser.add_argument("--repo-url", default=DEFAULT_REPO_URL, help="源码链接指向的仓库地址")
    parser.add_argument("--branch", default=DEFAULT_BRANCH, help="源码链接指向的分支名")
    args = parser.parse_args(argv)

    if args.action == "stage":
        stage_site_sources(repo_url=args.repo_url, branch=args.branch)
        print(f"Staged docs -> {SRC_DIR.relative_to(ROOT)}")
        return 0

    if args.action == "build":
        elapsed = run_build(
            repo_url=args.repo_url,
            branch=args.branch,
            strict=args.strict,
            live_reload=False,
            quiet=not args.verbose,
        )
        print(f"Built docs in {elapsed:.2f}s -> {SITE_DIR.relative_to(ROOT)}")
        return 0

    bind_host = "127.0.0.1" if args.private else args.host
    port = find_free_port(bind_host, args.port, strict_port=args.strict_port)
    if args.port != 0 and port != args.port:
        print(f"Port {args.port} is in use, using {port} instead.", flush=True)

    watch = not args.no_watch
    elapsed = run_build(
        repo_url=args.repo_url,
        branch=args.branch,
        strict=args.strict,
        live_reload=watch,
        quiet=not args.verbose,
    )

    stop_event = threading.Event()
    if watch:
        start_watch_thread(
            repo_url=args.repo_url,
            branch=args.branch,
            strict=args.strict,
            stop_event=stop_event,
        )

    handler = functools.partial(_QuietHandler, directory=str(SITE_DIR))
    with _ReusableThreadingServer((bind_host, port), handler) as httpd:
        print_access_banner(bind_host, port, elapsed=elapsed)
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            print(flush=True)
        finally:
            stop_event.set()
    return 0


if __name__ == "__main__":
    sys.exit(main())
