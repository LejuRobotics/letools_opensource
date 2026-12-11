# -*- coding: utf-8 -*-
"""文档站链接可达性与篇目数的机械断言。

纯文件系统扫描：不依赖 ROS，不 import 项目代码，秒级完成。
只断言外部可观察行为（目标文件存在、篇目数），不断言正文内容。

与 ``test_docs_structure.py`` 分开成两个模块：那边管「目录长对了没有」，
这边管「点得开吗、数对得上吗」，扫描逻辑完全不同，合并只会让两边都难读。
凡是「路径在不在、文件有几个」的存在性断言都归那边，本模块只管链接可达性与篇目数。
"""

import re
import urllib.parse
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]

# 不扫描：git 子模块（内容不属于本仓库）、第三方 vendored 包
EXCLUDED_PREFIXES = (
    "drivers/leju/kuavo_humanoid_sdk/",  # git submodule
    "third_party/",
    # 上游第三方 ROS 包，README 里引用的 AUTHORS.md / LICENSE 未随包引入
    "infrastructure/ros_packages/src/kuavo_tf2_web_republisher/",
)

# 用户 2026-10-10 定案：扩大到全仓源码目录（原先只扫 docs/**/*.md 与根 README.md）
# docs_internal/ 在仓库根，显式列出以扫描内部文档链接。
SCAN_ROOTS = (
    "docs",
    "docs_internal",
    "README.md",
    "apps",
    "orchestration",
    "adapters",
    "core",
    "skills",
    "drivers",
    "infrastructure",
)

# 各章顶层 Markdown 篇目数。
CHAPTER_ARTICLE_COUNTS = {
    "01-概述": 2,
    "02-环境安装": 2,
    "03-快速上手": 3,
    "04-接口说明": 8,
    "05-案例示教": 6,
    "06-进阶开发": 3,
    "07-常见问题": 7,
}
TOTAL_ARTICLES = sum(CHAPTER_ARTICLE_COUNTS.values())

# 历史失效链接已修复或取消链接；后续新增失效链接不允许入库。
KNOWN_DEAD_LINKS = ()


def _without_code_blocks(text):
    """屏蔽代码围栏与 HTML 注释，保留换行供错误定位使用。"""
    lines = []
    fence = None
    for line in text.splitlines(keepends=True):
        match = re.match(r"^\s{0,3}(?:>\s*)?(`{3,}|~{3,})(.*)$", line)
        masked = fence is not None or match is not None
        if match:
            marker, suffix = match.groups()
            if fence is None:
                fence = marker
            elif marker[0] == fence[0] and len(marker) >= len(fence) and not suffix.strip():
                fence = None
        lines.append(re.sub(r"[^\r\n]", " ", line) if masked else line)
    return re.sub(
        r"<!--[\s\S]*?-->",
        lambda match: re.sub(r"[^\r\n]", " ", match.group()),
        "".join(lines),
    )


def _iter_markdown_links(text):
    """逐个产出代码围栏之外的 Markdown 链接目标。

    按括号深度配对，避免含半角括号的文件名或 URL 被提前截断。
    """
    text = _without_code_blocks(text)
    cursor = 0
    while True:
        open_at = text.find("](", cursor)
        if open_at < 0:
            return
        i = open_at + 2
        depth = 1
        while i < len(text) and depth:
            if text[i] == "(":
                depth += 1
            elif text[i] == ")":
                depth -= 1
            i += 1
        yield text[open_at + 2 : i - 1]
        cursor = i


# 跨文件锚点校验只关心的范围：文档站自身（不含各模块 README 与源码注释）
DOC_SITE_ROOTS = ("docs", "README.md")


def _is_skipped_target(target):
    """外链、纯锚点、绝对路径都不归本测试管。"""
    return target.startswith(("http://", "https://", "mailto:", "#", "/"))


def _split_target(raw):
    """把链接目标原文拆成 ``(路径, 锚点)``：按写法取出目标串，再切开 ``#`` 与 ``?query``。

    CommonMark 的目标串有两种写法：``<路径>``（**允许含空格**，可后跟 ``"标题"``）与
    裸路径（**不得含空格**，同样可后跟标题）。两种都要能解析：本仓的篇名含空格
    （``10-Skill→Node→场景 层级关系与选型建议.md``），写法是 ``<...>``，
    不剥尖括号就会把好好的链接读成断链。

    含空格却**没**用 ``<>`` 包起来的写法不是合法链接（渲染器不会生成 ``<a>``），
    由 ``test_no_unescaped_space_in_link_target`` 单独报出；这里仍按原样取出，
    以便该用例能指出具体是哪个目标。
    """
    text = raw.strip()
    if text.startswith("<"):
        close_at = text.find(">")
        target = text[1:close_at] if close_at >= 0 else text[1:]
    else:
        # 剥掉可选标题：目标串与标题之间以空白 + 引号分隔
        target = re.split(r"""\s+["']""", text, maxsplit=1)[0]
    path_part, _, anchor = target.partition("#")
    return path_part.split("?")[0], anchor


# 目标串里未被 ``<>`` 包住的空白字符：这种写法渲染器不认，链文本会原样显示成字面量。
_UNESCAPED_SPACE_RE = re.compile(r"[ \t]")


def _iter_markdown_sources(roots):
    """按根枚举 .md：目录取 ``**/*.md``，文件直收；跳过 ``__pycache__`` 与排除前缀。"""
    for root in roots:
        path = REPO_ROOT / root
        candidates = path.glob("**/*.md") if path.is_dir() else [path]
        for source in candidates:
            if not source.is_file() or "__pycache__" in source.parts:
                continue
            if source.relative_to(REPO_ROOT).as_posix().startswith(EXCLUDED_PREFIXES):
                continue
            yield source


def _collect_dead_links():
    """扫描 SCAN_ROOTS 下的全部 .md，返回 (源文件, 目标) 集合。"""
    dead = set()
    for source in _iter_markdown_sources(SCAN_ROOTS):
        rel = source.relative_to(REPO_ROOT).as_posix()
        text = source.read_text(encoding="utf-8", errors="replace")
        for raw in _iter_markdown_links(text):
            raw = raw.strip()
            if not raw or _is_skipped_target(raw):
                continue
            target = urllib.parse.unquote(_split_target(raw)[0])
            if not target:
                continue
            if not (source.parent / target).exists():
                dead.add((rel, target))
    return dead


def _heading_slug(heading):
    """近似 GitHub 的标题锚点算法：小写 → 去掉标点与 emoji（保留字母/数字/下划线/空格/连字符）→ 空格换连字符。"""
    slug = heading.strip().lower()
    slug = re.sub(r"[^\w\s-]", "", slug)  # \w 含下划线，故下划线保留
    return slug.replace(" ", "-")


def _iter_heading_slugs(path):
    """收集标题锚点和显式 HTML 锚点，跳过代码围栏与注释。

    标题使用 GitHub 风格 slug；重复标题按出现次序添加 -1、-2 等后缀。
    含 emoji 的章节可声明显式 id，使链接不依赖阅读器的 slug 规则。
    """
    text = _without_code_blocks(path.read_text(encoding="utf-8", errors="replace"))
    slugs = set(re.findall(
        r'''<(?:[A-Za-z][\w:-]*)\b[^>]*?\b(?:id|name)\s*=\s*["']([^"']+)["']''',
        text,
    ))
    seen = set()
    for line in text.splitlines():
        match = re.match(r"^\s{0,3}#{1,6}\s+(.+?)(?:\s+#+)?\s*$", line)
        if match:
            base = _heading_slug(match.group(1))
            slug = base
            suffix = 0
            while slug in seen:
                suffix += 1
                slug = f"{base}-{suffix}"
            seen.add(slug)
            slugs.add(slug)
    return slugs


@pytest.mark.unit
def test_no_dead_links_beyond_baseline():
    """除已登记基线外，不得出现新的死链。

    基线说明见 ``KNOWN_DEAD_LINKS``；文档站首页与根 README 的交叉引用均已可达，
    全库死链数恰好等于基线条数。
    """
    assert len(KNOWN_DEAD_LINKS) == len(set(KNOWN_DEAD_LINKS)), (
        "基线条目重复：set() 差集会静默折叠，长度数字会撒谎"
    )
    unexpected = _collect_dead_links() - set(KNOWN_DEAD_LINKS)
    assert not unexpected, "出现新的死链：\n" + "\n".join(
        f"  {src} -> {dst}" for src, dst in sorted(unexpected)
    )


@pytest.mark.unit
def test_public_docs_do_not_link_to_internal_directories():
    """开源制成品排除所有 ``*_internal/`` 目录，公开文档的链接须在制成品中可达。"""
    internal_links = set()
    for source in _iter_markdown_sources(DOC_SITE_ROOTS):
        for raw in _iter_markdown_links(source.read_text(encoding="utf-8")):
            path, _ = _split_target(raw)
            if not path or _is_skipped_target(path):
                continue
            destination = (source.parent / urllib.parse.unquote(path)).resolve()
            if REPO_ROOT in destination.parents and any(
                part.endswith("_internal") for part in destination.relative_to(REPO_ROOT).parts
            ):
                internal_links.add((source.relative_to(REPO_ROOT).as_posix(), path))
    assert not internal_links, "公开文档链接到发布时排除的内部目录：\n" + "\n".join(
        f"  {source} -> {path}" for source, path in sorted(internal_links)
    )


@pytest.mark.unit
def test_baseline_entries_still_present():
    """基线条目必须仍然真的是死链。

    若某条被上游修好了，本用例会红，提醒把它从基线里删掉 —— 基线不该成为
    「永远不再检查」的垃圾桶。
    """
    dead = _collect_dead_links()
    fixed = [entry for entry in KNOWN_DEAD_LINKS if entry not in dead]
    assert not fixed, "基线条目已被修好，请从 KNOWN_DEAD_LINKS 移除：\n" + "\n".join(
        f"  {src} -> {dst}" for src, dst in sorted(fixed)
    )


@pytest.mark.unit
def test_cross_file_anchor_targets_exist():
    """跨文件链接的 #锚点必须命中目标 .md 的标题 slug 集合（零容忍，不设基线）。

    只查 ``DOC_SITE_ROOTS``（``docs/**/*.md`` 与根 ``README.md``）里「带路径 + 带 #锚点」的相对链接：
    外链、纯页内锚点、目标非 .md 或目标不存在的都跳过（后两者归死链用例管）。
    范围不跟着 ``SCAN_ROOTS`` 走：各模块 README 与源码注释不是文档站，锚点失配不归本用例。
    """
    missing = []
    for source in _iter_markdown_sources(DOC_SITE_ROOTS):
        text = source.read_text(encoding="utf-8", errors="replace")
        for raw in _iter_markdown_links(text):
            raw = raw.strip()
            if not raw or _is_skipped_target(raw) or "#" not in raw:
                continue
            path_part, anchor = _split_target(raw)
            if not path_part:
                continue  # 纯页内锚点
            target = urllib.parse.unquote(path_part)
            if not target.lower().endswith(".md"):
                continue
            target_path = (source.parent / target).resolve()
            if not target_path.is_file():
                continue  # 目标缺失归死链断言管
            if urllib.parse.unquote(anchor) not in _iter_heading_slugs(target_path):
                missing.append((str(source.relative_to(REPO_ROOT)), raw))
    assert not missing, "跨文件锚点失配：\n" + "\n".join(
        f"  {src} -> {raw}" for src, raw in sorted(missing)
    )


@pytest.mark.unit
def test_page_anchor_targets_exist():
    """全仓自有文档的页内与跨文件锚点必须存在，不能依赖站点模糊修复。"""
    missing = []
    anchor_cache = {}
    for source in _iter_markdown_sources(SCAN_ROOTS):
        text = source.read_text(encoding="utf-8", errors="replace")
        for raw in _iter_markdown_links(text):
            raw = raw.strip()
            if not raw or raw.startswith(("http://", "https://", "mailto:", "/")):
                continue
            path_part, anchor = _split_target(raw)
            if not anchor:
                continue
            target_path = (
                (source.parent / urllib.parse.unquote(path_part)).resolve()
                if path_part else source
            )
            if not target_path.is_file() or target_path.suffix.lower() != ".md":
                continue
            if target_path not in anchor_cache:
                anchor_cache[target_path] = _iter_heading_slugs(target_path)
            if urllib.parse.unquote(anchor) not in anchor_cache[target_path]:
                missing.append((str(source.relative_to(REPO_ROOT)), raw))
    assert not missing, "文档锚点失配：\n" + "\n".join(
        f"  {src} -> {raw}" for src, raw in sorted(missing)
    )


@pytest.mark.unit
def test_anchor_parser_handles_explicit_ids_and_duplicate_headings(tmp_path):
    source = tmp_path / "anchors.md"
    source.write_text(
        '<a id="quick-start"></a>\n'
        "## 🚀 快速开始\n"
        "## 运行步骤\n"
        "## 运行步骤\n"
        "```md\n## 不是真实标题\n<a id=\"code-only\"></a>\n```\n"
        "~~~md\n## 也不是真实标题\n~~~\n"
        '<!-- <a id="comment-only"></a> -->\n',
        encoding="utf-8",
    )
    assert _iter_heading_slugs(source) == {
        "quick-start", "-快速开始", "运行步骤", "运行步骤-1",
    }


@pytest.mark.unit
def test_link_parser_ignores_code_and_preserves_balanced_paths():
    text = (
        "[案例](案例(一).md)\n"
        '```md\n[示例](missing.md)\n```\n'
        '~~~md\n[示例](missing-too.md)\n~~~\n'
        '<!-- [旧链接](removed.md) -->\n'
        "[目录](#quick-start)\n"
    )
    assert list(_iter_markdown_links(text)) == ["案例(一).md", "#quick-start"]


@pytest.mark.unit
def test_no_unescaped_space_in_link_target():
    """带空格的链接目标必须写成 ``<路径>`` 或把空格写成 ``%20``，不能裸着写。

    渲染器对裸空格的写法不生成 ``<a>``，链文本会原样显示成字面量——**而文件本身存在**，
    所以死链断言看不见它（目标路径确实可解析），只能靠这条形态校验兜住。

    判定范围与 ``KNOWN_DEAD_LINKS`` 无关：这是**形态**约束（写法对不对），
    不是**可达性**约束（点不点得开）。已登记的基线条目是历史欠账，不是让新错误
    合法化的依据，故基线不参与本用例。
    """
    offenders = []
    for source in _iter_markdown_sources(SCAN_ROOTS):
        rel = source.relative_to(REPO_ROOT).as_posix()
        text = _without_code_blocks(source.read_text(encoding="utf-8", errors="replace"))
        for lineno, line in enumerate(text.splitlines(), 1):
            for raw in _iter_markdown_links(line):
                stripped = raw.strip()
                if not stripped or _is_skipped_target(stripped) or stripped.startswith("<"):
                    continue
                target = re.split(r"""\s+["']""", stripped, maxsplit=1)[0]
                if _UNESCAPED_SPACE_RE.search(target):
                    offenders.append(
                        f"  {rel}:{lineno} 目标原文 {stripped!r}；"
                        f"期望：写成 <{target}> 或把空格写成 %20，实际：裸空格"
                    )
    assert not offenders, "链接目标含未转义空格：\n" + "\n".join(offenders)


@pytest.mark.unit
@pytest.mark.parametrize("chapter,expected", sorted(CHAPTER_ARTICLE_COUNTS.items()))
def test_chapter_article_count(chapter, expected):
    """每章顶层 .md 篇数等于目标数（不含章内子目录）。"""
    directory = REPO_ROOT / "docs" / chapter
    assert directory.is_dir(), f"缺少章节目录 docs/{chapter}/"
    actual = len(list(directory.glob("*.md")))
    assert actual == expected, f"docs/{chapter}/ 篇数为 {actual}，期望 {expected}"


@pytest.mark.unit
def test_total_article_count():
    """核对七章正文的篇目合计。公开文档首页另列。"""
    total = sum(
        len(list((REPO_ROOT / "docs" / chapter).glob("*.md")))
        for chapter in CHAPTER_ARTICLE_COUNTS
    )
    assert total == TOTAL_ARTICLES, f"篇目合计 {total}，期望 {TOTAL_ARTICLES}"
    assert (REPO_ROOT / "docs" / "README.md").is_file(), "缺少首页 docs/README.md"


@pytest.mark.unit
def test_readme_nav_covers_every_chapter():
    """首页必须提供通往各章节的导航。"""
    text = (REPO_ROOT / "docs" / "README.md").read_text(encoding="utf-8")
    missing = [name for name in CHAPTER_ARTICLE_COUNTS if f"(./{name}/" not in text]
    assert not missing, f"docs/README.md 导航缺少：{missing}"
