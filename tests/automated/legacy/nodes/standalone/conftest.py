"""节点离线测试不得读写现场托盘的标定和已占槽位。"""

import sys

import pytest


@pytest.fixture(autouse=True)
def _isolate_pallet_record(monkeypatch, request):
    # 只替换 V2 节点的默认路径。保留显式路径，其他节点测试也无需导入视觉依赖。
    node = sys.modules.get("orchestration.nodes.node_pallet_servo_v2")
    if node is None:
        return
    resolve = node.resolve_record_path

    def isolated(raw=""):
        if str(raw or "").strip():
            return resolve(raw)
        return request.getfixturevalue("tmp_path") / "pallet_servo_pallet_record.json"

    monkeypatch.setattr(node, "resolve_record_path", isolated)
