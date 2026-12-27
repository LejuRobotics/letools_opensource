# 添加行为树Node

以下路径以LeTools仓库根目录为基准。Node负责读取参数、调用Skill、写回黑板和报告行为树状态。已有技能可直接复用，参考[GetTorsoJoint](../../orchestration/nodes/get_torso_joint.py)。若跟着示例新增按名称读取角度的功能，先完成[Skill接入](../custom_skill/README.md)。

## 复制与接入

1. 复制[节点模板](custom_node.py)为`orchestration/nodes/read_torso_angle.py`。将`CustomNode`改为`ReadTorsoAngle`，保留`BaseAction`和构造参数`name, label, namespace, params`。
2. 删除模板导入，改用`from skills.state.read_torso_angle import JOINT_NAMES, ReadTorsoAngleParams, ReadTorsoAngleSkill`。依次替换`CustomSkillParams`和`CustomSkill`，包括类型注解和实例化位置。
3. 核对`@define_manifest`中的输入、输出、类型、单位和默认值。工厂传入的参数可能由`ParamsWrapper`包装，嵌套项通过点号路径读取，例如`self.params.get("target.x")`。
4. [工厂](../../orchestration/engine/behavior_tree_factory.py)递归扫描节点目录。它将文件名按下划线分词后逐词首字母大写，例如`get_arm_ik_result.py`对应`GetArmIkResult`。检查所有子目录中有无重名。运行时无需手写注册表。需要在网页编辑器中选择时，另查`orchestration/web_ui/node.json`。

## 每轮如何执行

| 方法 | 处理内容 |
|---|---|
| `initialise()` | 重置状态。检查输入、输出键和冲突，清空旧输出，再读取本轮参数。干跑只校验输入，正式执行时才取得共享硬件。 |
| `update()` | 先检查失败，保留原因并返回`FAILURE`。成功后写回角度，返回`SUCCESS`。持续动作未完成时返回`RUNNING`，避免重复下发。 |
| `terminate()` | 本例只读一次。若存在在途动作，需要通知Skill取消并处理清理失败，参考[MoveChassisVelocity](../../orchestration/nodes/move_chassis_velocity.py)。 |

## 放进行为树

接入示例后，把下面的动作放进案例子树的`childs`列表。这里的`name`是类名，带`.json`的名称才对应子树键。`CUSTOM`读取固定值，按黑板选择关节时见[动态绑定示例](../README.md#场景中的用法)。

```json
{
  "name": "ReadTorsoAngle",
  "label": "读取腰部偏航角",
  "params": {
    "joint_name": {"source": "CUSTOM", "value": "waist_yaw"},
    "output_key": {"source": "CUSTOM", "value": "measured_deg"}
  },
  "childs": [],
  "childBoard": []
}
```

## 如何确认接入成功

- 在`tests/automated/nodes/test_read_torso_angle_node.py`对正式类注入模拟硬件。检查同一轮只查询一次、下一轮能读取新值、失败时输出清空。跨层联调参考[真实节点索引测试](../../tests/test_torso_feedback_traj.py)。
- 使用`apps/test_upper_init/run_behavior_tree_json.py`的`--scenario`和`--dry-run`加载包含新节点的案例。不要手动向工厂缓存插入类。确认支持干跑后用`--tick-once`检查首次状态，并确认流程确实走到目标节点。
- 内部仓在`docs_internal/技术索引/11-节点清单.md`按相邻条目的格式补充小节，三级标题包含编号和用反引号包住的类名。人工入口参考`apps/test_internal/nodes/get_torso_joint.py`，按授权范围维护。

[返回模板总览](../README.md)
