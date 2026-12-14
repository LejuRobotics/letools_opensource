# -*- coding: utf-8 -*-
"""文档目录结构的不变量断言。

纯文件系统扫描：不依赖 ROS，不 import 项目代码，秒级完成。
只断言外部可观察行为（目录名、文件存在），不断言正文内容，
这样正文怎么改写测试都不会误报。
"""

from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
DOCS = REPO_ROOT / "docs"

# 内部文档面：在**仓库根**，与 module_internal/ 等同级（不在 docs/ 下）。
# 2026-10-10 第二次定案把它从 docs/ 移出；CI 的 rsync --exclude='*_internal/'
# 按 basename 匹配，两种位置实测均正确排除。
DOCS_INTERNAL = REPO_ROOT / "docs_internal"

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

# 此清单跟踪必须留在 docs_internal/ 的文件，允许新增文档。
DOCS_INTERNAL_FILES = (
    "00-技能节点场景速查.md",
    "托盘伺服部署与跑通.md",
    "app_debug_reference/README.md",
    "app_debug_reference/TEST_SCRIPT_MAPPING.md",
    "architecture/PYTREES_NODE_CLASSIFICATION.md",
    "architecture/STUDIO_EMBODIED_MIGRATION_BLUEPRINT.md",
    "architecture/TEST_REFACTORED_SKILL_MAPPING.md",
    "guides/CAMERA_HARDWARE_TEST_GUIDE.md",
    "guides/CI_GUIDE.md",
    "guides/CODE_REVIEW_CHECKLIST.md",
    "guides/DEPALLETIZE_BIN_MIGRATION_GUIDE.md",
    "guides/LOGGING_COMPLETE_GUIDE.md",
    "guides/ROS_ADAPTER_BEST_PRACTICES.md",
    "guides/SDK_Integration_Guide.md",
    "ros2/README.md",
    "ros2_opensource/README.md",
    "技术索引/04-skills-原子技能.md",
    "技术索引/11-节点清单.md",
    "文档全量书写计划.md",
    "文档改进方案-2026-11-13.md",
    "阶段二接口草稿核验记录.md",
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


@pytest.mark.unit
def test_docs_internal_moved_to_root():
    """docs_internal/ 在仓库根（与 module_internal/ 同级），受保护文件都在。"""
    assert DOCS_INTERNAL.is_dir(), "缺少仓库根 docs_internal/"
    assert not (DOCS / "docs_internal").exists(), "docs/docs_internal/ 应已移走"
    missing = [name for name in DOCS_INTERNAL_FILES if not (DOCS_INTERNAL / name).is_file()]
    assert not missing, f"docs_internal/ 缺少文件：{missing}"
    leaked = [name for name in DOCS_INTERNAL_FILES if (DOCS / name).exists()]
    assert not leaked, f"docs/ 包含内部文件：{leaked}"
