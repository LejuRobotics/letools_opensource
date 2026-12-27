"""读取一个躯干关节角（deg），每次进入时重新读取输入。

复制到 orchestration/nodes/<功能名>.py 后，按文件名修改类名和场景中的 name。
替换下方的模板导入，更新参数清单和输出键。接入步骤见 templates/custom_node/README.md。
"""

import os
from typing import Optional

from py_trees.common import Access, Status

from core.domain.result import Result
from orchestration.nodes.base_node import BaseAction
from orchestration.shared_hardware import get_shared_hardware
from orchestration.utils.blackboard_path import read_blackboard_path
from orchestration.utils.manifest_decorators import define_manifest

# 落地时改为生产Skill的实际路径，例如skills.state.read_torso_angle。
from templates.custom_skill.custom_skill import CustomSkill, CustomSkillParams, JOINT_NAMES


@define_manifest(
    label="读取指定躯干关节角",
    category=["motion", "torso"],
    tree_type="studio_smoke",
    description="按关节名查询缓存角度（deg），干跑只检查输入。",
    params=[
        {"name": "joint_name", "type": "string", "required": True,
         "options": list(JOINT_NAMES), "description": "要读取的关节名"},
        {"name": "output_key", "type": "string", "default": "angle_deg",
         "description": "黑板输出键，使用固定键名"},
    ],
    inputs=[],
    outputs=[{"name": "angle_deg", "type": "float", "description": "关节角（deg）"}],
)
class CustomNode(BaseAction):
    def __init__(self, name: str, label: str, namespace: str, params: dict) -> None:
        super().__init__(name, label, namespace, params)
        self._skill: Optional[CustomSkill] = None
        self._result: Optional[Result] = None
        self._output_key = "angle_deg"

    def initialise(self) -> None:
        self._skill = None
        self._result = None
        try:
            key = self.params.get("output_key", "angle_deg")
            if (not isinstance(key, str) or not key.strip().isidentifier()
                    or "output_key__board_key" in self.params):
                raise ValueError("output_key须为固定的单个标识符，例如angle_deg")
            self._output_key = key.strip()
            # READ_BOARD 的绑定键由工厂保留，每次进入都要取当前值。
            path = self.params.get("joint_name__board_key")
            if isinstance(path, str):
                root, *segments = path.split(".")
                if root.lstrip("/") == self._output_key or any(
                    part in ("{" + self._output_key + "}", "{/" + self._output_key + "}")
                    for part in segments
                ):
                    raise ValueError("输入与输出不能共用同一个黑板键")

            # 缺参、读取失败或干跑时，不能让下游读到上一轮的角度。
            self.global_blackboard.register_key(key=self._output_key, access=Access.WRITE)
            self.global_blackboard.set(self._output_key, None)
            joint = self.params.get("joint_name")
            if "joint_name__board_key" in self.params:
                joint = read_blackboard_path(self.global_blackboard, path)

            self._skill = CustomSkill(hardware=None)
            result = self._skill.initialize(CustomSkillParams(joint_name=joint))
            if not result.success:
                self._result = result
            elif os.environ.get("STUDIO_DRY_RUN", "").lower() in ("1", "true", "yes"):
                self._result = Result.ok("dry-run输入有效，未读取硬件反馈")
            else:
                self._skill.hardware = get_shared_hardware()
        except Exception as exc:
            self._result = Result.fail(f"初始化关节查询失败，{exc}")

    def update(self) -> Status:
        if self._result is None:
            try:
                if self._skill is None:
                    raise RuntimeError("节点尚未初始化")
                self._result = self._skill.execute()
                if self._result.success:
                    self.global_blackboard.set(self._output_key, self._result.data)
            except Exception as exc:
                self._result = Result.fail(f"查询或写入关节角失败，{exc}")
        self.feedback_message = self._result.message
        return Status.SUCCESS if self._result.success else Status.FAILURE
