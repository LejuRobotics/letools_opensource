# LeTools开发模板

从仓库根目录执行下列命令。按需求复制模板，在目标目录完成开发。新增硬件功能时，依次核对Adapter方法、Skill和Node，已有能力直接复用。

| 需求 | 选哪个模板 | 复制和修改什么 |
|---|---|---|
| 用已有动作搭一个新流程 | [场景说明](custom_scenario/README.md) · [配置](custom_scenario/) | 复制三份JSON到`orchestration/scenarios/<案例名>/`，改主树名称、子树步骤和黑板参数。 |
| 让行为树使用已有能力 | [Node说明](custom_node/README.md) · [代码](custom_node/custom_node.py) | 复制单个Python文件到`orchestration/nodes/`。改文件名、类名、参数声明、Skill导入及黑板键。 |
| 加入参数校验、状态判断或组合动作 | [Skill说明](custom_skill/README.md) · [代码](custom_skill/custom_skill.py) | 复制单个Python文件到`skills/<领域>/`。改参数类、技能类、功能名和实际调用。 |
| 设备还没有所需方法 | [Adapter说明](custom_adapter/README.md) · [代码](custom_adapter/custom_adapter.py) | 先查`core/interfaces/`。ROS1轮式优先在`adapters/hardware/leju_wheeled/mixins/`的现有Mixin里增加方法，只取所需方法和导入。 |

## 检查黑板传参

`WaitSeconds`干跑时跳过读参和计时。下面在原模板上读取节点参数，再只改内存中的黑板值，检查同一节点能否读到1.25秒。命令不改JSON，不启动设备。

```bash
STUDIO_DRY_RUN=1 python3 - <<'PY'
from py_trees.blackboard import Client
from orchestration.engine.behavior_tree_factory import BehaviorTreeFactory
from orchestration.utils.blackboard_utils import apply_flat_board_json
from orchestration.nodes.control.wait_seconds import WaitSeconds

board = Client(name="check_wait")
base = "templates/custom_scenario/"
apply_flat_board_json(board, base + "board.json")
factory = BehaviorTreeFactory(board, subtree_json_path=base + "py_tree_child.json")
tree = factory.load_tree_from_json(base + "py_tree.json")
wait = next(n for n in tree.root.iterate() if isinstance(n, WaitSeconds))
assert wait._param("duration_sec") == 0.5
board.set("prepare_wait_sec", 1.25)
assert wait._param("duration_sec") == 1.25
print("prepare_wait_sec -> duration_sec 通过")
PY
```

## 新增一个功能

先看已有的[GetTorsoJoint节点](../orchestration/nodes/get_torso_joint.py)、[GetTorsoJointSkill技能](../skills/state/get_torso_joint.py)和[IHardware契约](../core/interfaces/i_hardware.py)。读取四个躯干角时，直接使用这个节点。下文用“按关节名读取其中一个角度”演示如何扩展。示例功能名为`read_torso_angle`，仓库没有预装这个节点。

| 层 | 目标位置 | 接入后的名称 |
|---|---|---|
| Adapter | 已有`adapters/hardware/leju_wheeled/mixins/torso_mixin.py` | 复用`get_torso_joint()`，不增加同名方法。 |
| Skill | `skills/state/read_torso_angle.py` | `ReadTorsoAngleParams`、`ReadTorsoAngleSkill`，从四个角度中取一项。 |
| Node | `orchestration/nodes/read_torso_angle.py` | `ReadTorsoAngle`，读取输入并把角度写入黑板。 |
| 测试 | `tests/automated/skills/test_read_torso_angle_skill.py`、`tests/automated/nodes/test_read_torso_angle_node.py` | 从正式路径导入，模拟硬件反馈。跨层测试放`tests/automated/integration/`。 |

先按[Skill说明](custom_skill/README.md)替换参数类和技能类，再按[Node说明](custom_node/README.md)修改节点。生产Node中的导入应指向副本。

```python
from skills.state.read_torso_angle import JOINT_NAMES, ReadTorsoAngleParams, ReadTorsoAngleSkill
```

### 场景中的用法

接入后，在新案例的`board.json`中增加`"selected_joint": "waist_yaw"`，把下面的动作放入子树的`childs`列表。单独验证时，可在场景副本里用它替换原来的`WaitSeconds`。动作`name`与类名一致，`output_key`使用独立的固定键名。

```json
{
  "name": "ReadTorsoAngle",
  "label": "读取腰部偏航角",
  "params": {
    "joint_name": {"source": "READ_BOARD", "board_key": "selected_joint"},
    "output_key": {"source": "CUSTOM", "value": "measured_deg"}
  },
  "childs": [],
  "childBoard": []
}
```

再次进入该节点时会重新读取`selected_joint`。干跑只检查输入，`measured_deg`保持为空。正式读取的缓存角度不能单独证明动作到位。

### 验证示例

在仓库根目录检查[Skill模板](../tests/automated/skills/test_custom_skill.py)，再用公共入口加载原始场景。

```bash
python3 -m pytest -q -m unit tests/automated/skills/test_custom_skill.py
python3 apps/test_upper_init/run_behavior_tree_json.py --scenario templates/custom_scenario --dry-run --tick-once
```

第一条使用模拟硬件检查关节选择。第二条执行模板中的等待节点，首次tick应返回`Status.SUCCESS`。接入新节点后，将`--scenario`改为新案例的路径，再检查工厂能否找到新文件和类。

### 改成运动接口时

- 单次发令参考[头部控制](../skills/motion/set_head_pose.py)，注明成功代表发送、受理还是实测到位。
- 需要等待或停止的动作参考[底盘速度技能](../skills/motion/move_chassis_velocity.py)和[对应节点](../orchestration/nodes/move_chassis_velocity.py)。每轮只启动一次，持续检查进度，未完成时返回`RUNNING`。中断时处理取消并核对停止结果。
- 基类超时无法抢占已阻塞的SDK调用。使用模拟对象检验超时与停止，禁止用查询模板的单次返回替代运动验收。
