# -*- coding: utf-8 -*-
"""文档目录结构的不变量断言。

纯文件系统扫描：不依赖 ROS，不 import 项目代码，秒级完成。
只断言外部可观察行为（目录名、文件存在），不断言正文内容，
这样正文怎么改写测试都不会误报。
"""

from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
DOCS = REPO_ROOT / "docs"

# 公开文档的七个章节目录。
CHAPTERS = (
    "01-概述",
    "02-环境安装",
    "03-快速上手",
    "04-接口说明",
    "05-案例示教",
    "06-进阶开发",
    "07-常见问题",
)


@pytest.mark.unit
@pytest.mark.parametrize("name", CHAPTERS)
def test_chapter_directory_exists(name):
    """七个章节目录逐个存在且是目录。"""
    assert (DOCS / name).is_dir(), f"缺少章节目录 docs/{name}/"


@pytest.mark.unit
def test_all_chapters_present():
    """公开文档的编号目录与章目清单一致。"""
    actual = {
        path.name
        for path in DOCS.iterdir()
        if path.is_dir() and path.name[:2].isdigit() and path.name[2:3] == "-"
    }
    expected = set(CHAPTERS)
    assert actual == expected, (
        f"章节目录缺少 {sorted(expected - actual)}，多出 {sorted(actual - expected)}"
    )


@pytest.mark.unit
def test_homepage_exists():
    """首页 docs/README.md 存在且非空。"""
    homepage = DOCS / "README.md"
    assert homepage.is_file(), "缺少首页 docs/README.md"
    assert homepage.stat().st_size > 0, "docs/README.md 是空文件"


@pytest.mark.unit
def test_adr_not_in_repo():
    """ADR 已移出仓库（用户 2026-10-10 定案：设计决策不含公开面）。

    迁到仓库外 ``.scratch/letools-docs-restructure/adr/``；此处只断言它不再
    出现于仓库内，防止以后不小心把它加回来。
    """
    assert not (DOCS / "adr").exists(), "docs/adr/ 应已移出仓库"
    assert not (REPO_ROOT / "docs" / "adr").exists(), "docs/adr/ 应已移出仓库"


@pytest.mark.unit
def test_docs0929_directory_gone():
    """旧素材目录 docs0929/ 整个消失（内容已按章归口）。"""
    assert not (DOCS / "docs0929").exists(), "docs/docs0929/ 仍然存在"


@pytest.mark.unit
def test_no_executables_under_docs():
    """docs/ 下不再躺着可执行文件（3 个脚本已移出）。"""
    stray = [
        str(p.relative_to(REPO_ROOT))
        for pattern in ("*.sh", "*.py")
        for p in DOCS.rglob(pattern)
        if "__pycache__" not in p.parts
    ]
    assert not stray, "docs/ 下不应存在脚本：" + ", ".join(sorted(stray))
