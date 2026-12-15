"""仓库文档完整性与防漂移回归测试，不依赖 ROS 或网络。"""

import importlib.util
import re
import socket
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def _load_build_site_module():
    spec = importlib.util.spec_from_file_location(
        "multipanda_docs_build_site", ROOT / "tools/docs/build_site.py"
    )
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module
INLINE_LINK_RE = re.compile(r"!?\[[^\]]*\]\(([^)\s]+)(?:\s+\"[^\"]*\")?\)")
REF_DEF_RE = re.compile(r"^\[([^\]]+)\]:\s*(\S+)", re.MULTILINE)
CODE_SPAN_RE = re.compile(r"`[^`]*`")
DOMAIN_ID_RE = re.compile(r"ROS_DOMAIN_ID=(\d+)")

ALWAYS_BANNED_PATTERNS = (
    "/home/developer/multipanda_ws",
    "tools/native/",
    "Felix_README.md",
    "mmc_demo_script.py",
    "experiments.zh-CN.md",
    "real_tactile_panda.zh-CN.md",
    "jazzy-validation.zh-CN.md",
)

NON_DOCKER_BANNED_PATTERNS = (
    "~/multipanda_ws",
    "./src/tools/env/build_jazzy",
)

PRIMARY_DOC_LEGACY_CLI_PATTERNS = (
    "./panda setup",
    "./panda build",
    "./panda sim",
    "./panda demo",
    "./panda shell",
    "./panda status",
    "./panda ctl",
    "./panda analyze",
    "./panda ros2",
)


def repo_markdown_files() -> list[Path]:
    """收集主仓库维护的所有 Markdown 文档（不含子模块和构建产物）。"""
    files: set[Path] = set()
    files.update(ROOT.glob("*.md"))
    files.update((ROOT / "docs").rglob("*.md"))
    for path in (ROOT / "packages").rglob("*.md"):
        if ".pytest_cache" not in path.parts:
            files.add(path)
    return sorted(files)


def strip_fenced_code(text: str) -> str:
    """移除围栏代码块，避免误解析示例代码中的链接或标题。"""
    out: list[str] = []
    in_fence = False
    for line in text.splitlines():
        if line.lstrip().startswith("```"):
            in_fence = not in_fence
            continue
        if not in_fence:
            out.append(line)
    return "\n".join(out)


def github_slug(heading: str) -> str:
    """按 GitHub Markdown 规则将标题转为锚点 slug。"""
    text = heading.strip().lower()
    text = re.sub(r"[`*_]", "", text)
    text = re.sub(r"[^\w\s\-\u4e00-\u9fff]", "", text)
    return re.sub(r"\s+", "-", text)


def collect_heading_slugs(path: Path) -> set[str]:
    """提取 Markdown 文件中的所有标题锚点（含重复标题计数后缀）。"""
    slugs: set[str] = set()
    counts: dict[str, int] = {}
    for line in strip_fenced_code(path.read_text(encoding="utf-8")).splitlines():
        match = re.match(r"^#{1,6}\s+(.*)$", line)
        if not match:
            continue
        base = github_slug(match.group(1))
        idx = counts.get(base, 0)
        counts[base] = idx + 1
        slugs.add(base if idx == 0 else f"{base}-{idx}")
    return slugs


class DocsIntegrityTests(unittest.TestCase):
    def test_required_docs_and_compliance_files_exist(self) -> None:
        required = (
            "LICENSE",
            "NOTICE",
            "README.md",
            "README.zh-CN.md",
            "CHANGELOG.md",
            "docs/main.md",
            "docs/guides/installation.md",
            "docs/guides/fallback-environments.md",
            "docs/guides/real-robot.md",
            "docs/guides/real-tactile-panda.md",
            "docs/guides/experiments.md",
            "docs/validation/README.md",
            "packages/franka_multi_mode_controller/panda_motion_generators/README.md",
        )
        missing = [rel for rel in required if not (ROOT / rel).exists()]
        self.assertEqual(missing, [], f"缺少必需文档或合规文件: {missing}")

    def test_markdown_links_and_anchors_resolve(self) -> None:
        docs = repo_markdown_files()
        heading_cache: dict[Path, set[str]] = {}
        errors: list[str] = []

        for doc in docs:
            rel_doc = doc.relative_to(ROOT)
            body = strip_fenced_code(doc.read_text(encoding="utf-8"))
            targets = [
                *INLINE_LINK_RE.findall(CODE_SPAN_RE.sub("", body)),
                *(match.group(2) for match in REF_DEF_RE.finditer(body)),
            ]
            for raw_target in targets:
                target = raw_target.strip("<>")
                if target.startswith(("http://", "https://", "mailto:")):
                    continue
                path_part, _, anchor = target.partition("#")
                resolved = doc.resolve() if not path_part else (doc.parent / path_part).resolve()
                if not resolved.exists():
                    errors.append(f"{rel_doc}: 目标不存在 -> {target}")
                    continue
                if anchor and resolved.is_file() and resolved.suffix == ".md":
                    slugs = heading_cache.setdefault(resolved, collect_heading_slugs(resolved))
                    if anchor not in slugs:
                        errors.append(
                            f"{rel_doc}: 锚点 #{anchor} 不存在于 {resolved.relative_to(ROOT)}"
                        )

        self.assertEqual(errors, [], "\n".join(errors))

    def test_no_unused_reference_link_definitions(self) -> None:
        unused: list[str] = []
        for doc in repo_markdown_files():
            body = strip_fenced_code(doc.read_text(encoding="utf-8"))
            for match in REF_DEF_RE.finditer(body):
                key = match.group(1)
                rest = body[: match.start()] + body[match.end() :]
                if f"[{key}]" not in rest:
                    unused.append(f"{doc.relative_to(ROOT)}: [{key}]")
        self.assertEqual(unused, [], f"发现未使用的引用链接定义: {unused}")

    def test_no_stale_paths_or_legacy_names(self) -> None:
        violations: list[str] = []
        for doc in repo_markdown_files():
            rel = doc.relative_to(ROOT).as_posix()
            if rel == "CHANGELOG.md":
                continue
            text = doc.read_text(encoding="utf-8")
            for pattern in ALWAYS_BANNED_PATTERNS:
                if pattern in text:
                    violations.append(f"{rel}: 包含已废弃路径/名称 {pattern!r}")
            if rel != "docs/guides/fallback-environments.md":
                for pattern in NON_DOCKER_BANNED_PATTERNS:
                    if pattern in text:
                        violations.append(f"{rel}: 包含仅限旧 Docker 环境的命令/路径 {pattern!r}")
            if rel not in ("docs/guides/fallback-environments.md", "docs/validation/README.md"):
                for pattern in PRIMARY_DOC_LEGACY_CLI_PATTERNS:
                    if pattern in text:
                        violations.append(f"{rel}: 主文档应统一使用 pixi run / pixi shell，勿写 {pattern!r}")
                for match in DOMAIN_ID_RE.finditer(text):
                    domain = int(match.group(1))
                    if 102 <= domain <= 214:
                        violations.append(
                            f"{rel}: ROS_DOMAIN_ID={domain} 落入 Linux 临时端口区间，请改用 0-101"
                        )
        self.assertEqual(violations, [], "\n".join(violations))

    def test_all_packages_indexed_in_docs_main(self) -> None:
        main_doc = (ROOT / "docs/main.md").read_text(encoding="utf-8")
        packages = sorted(p.name for p in (ROOT / "packages").iterdir() if p.is_dir())
        missing = [pkg for pkg in packages if pkg not in main_doc]
        self.assertEqual(missing, [], f"以下 ROS 2 包未在 docs/main.md 索引: {missing}")

    def test_site_page_map_covers_all_repo_docs(self) -> None:
        mod = _load_build_site_module()
        repo_docs = {p.relative_to(ROOT).as_posix() for p in repo_markdown_files()}
        mapped = set(mod.PAGE_MAP)
        self.assertEqual(repo_docs - mapped, set(), "存在未纳入文档站点 PAGE_MAP 的文档")
        self.assertEqual(mapped - repo_docs, set(), "PAGE_MAP 包含不存在的源文档")

    def test_site_transforms_alerts_and_tight_lists(self) -> None:
        mod = _load_build_site_module()
        sample = "> [!IMPORTANT]\n> 第一行\n> 第二行\n\n列表前说明：\n- 项一\n- 项二\n"
        transformed = mod.normalize_tight_lists(mod.convert_github_alerts(sample))
        self.assertIn("!!! important\n    第一行\n    第二行", transformed)
        self.assertIn("列表前说明：\n\n- 项一\n- 项二", transformed)

    def test_find_free_port_skips_occupied_port(self) -> None:
        mod = _load_build_site_module()
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as blocker:
            blocker.bind(("127.0.0.1", 0))
            blocker.listen(1)
            busy_port = blocker.getsockname()[1]
            chosen = mod.find_free_port("127.0.0.1", busy_port)
            self.assertNotEqual(chosen, busy_port)
            self.assertGreater(chosen, busy_port)
            with self.assertRaises(OSError):
                mod.find_free_port("127.0.0.1", busy_port, strict_port=True)


if __name__ == "__main__":
    unittest.main()
