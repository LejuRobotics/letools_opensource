"""为每个Node用例提供独立的py_trees黑板，结束后恢复进程原有状态。"""

from pathlib import Path

import pytest


@pytest.fixture(autouse=True)
def _isolate_blackboard(request, monkeypatch):
    # 两组Node用例共用隔离逻辑，其他测试无需导入py_trees。
    if "nodes" not in Path(request.module.__file__).resolve().relative_to(Path(__file__).resolve().parent).parts:
        return
    from py_trees.blackboard import Blackboard

    # 全局clear()也会删除其他测试在收集期间注册的客户端。
    monkeypatch.setattr(Blackboard, "storage", {})
    monkeypatch.setattr(Blackboard, "metadata", {})
    monkeypatch.setattr(Blackboard, "clients", {})
    monkeypatch.setattr(Blackboard, "activity_stream", None)
