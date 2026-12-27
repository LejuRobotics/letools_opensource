# 添加Skill

以下路径以LeTools仓库根目录为基准。Skill负责校验参数、决定调用哪些能力、跟踪完成状态并传回结果。已有[GetTorsoJointSkill](../../skills/state/get_torso_joint.py)能读取四个关节角。这里以“按名称取其中一个角度”演示新增`read_torso_angle`。

## 选择目录

| 主要职责 | 正式位置 | 同类实现 |
|---|---|---|
| 查询反馈、读写控制模式 | `skills/state/` | [躯干关节查询](../../skills/state/get_torso_joint.py) |
| 底盘、躯干、头部或联动 | `skills/motion/` | [头部控制](../../skills/motion/set_head_pose.py) |
| 双臂和末端操作 | `skills/manipulation/` | [双臂位姿](../../skills/manipulation/set_arm_pose.py) |
| 感知 | `skills/perception/` | [标签检测](../../skills/perception/detect_tag.py) |
| 等待等通用功能 | `skills/utility/` | [等待](../../skills/utility/wait_seconds.py) |

## 复制与改名

把[技能模板](custom_skill.py)单独复制为`skills/state/read_torso_angle.py`。先替换较长的名称，避免误把参数类改成`ReadTorsoAngleSkillParams`。

| 顺序 | 模板中的名称 | 副本中改成 |
|---|---|---|
| 1 | `CustomSkillParams` | `ReadTorsoAngleParams`，同步类型注解、校验和报错文本 |
| 2 | `CustomSkill` | `ReadTorsoAngleSkill` |
| 3 | `SKILL_NAME = "custom_skill"` | `SKILL_NAME = "read_torso_angle"`，参数类与技能实例共用该值 |

[Node](../custom_node/README.md)从`skills.state.read_torso_angle`导入类和`JOINT_NAMES`。Skill无需在行为树工厂注册。新文件使用实际领域路径，不要添加旧路径别名。

## 实现和验证

- 构造函数接收注入的硬件接口。调用方先执行`initialize(params)`，检查`result.success`后再调用`execute()`。
- `on_initialize()`清理上轮索引、校验关节名。非法输入直接失败，不访问设备。
- `on_execute()`调用[Adapter](../custom_adapter/README.md)的`get_torso_joint()`。失败时保留错误码和消息。成功时从四个度数中选一项，放在`Result.data`中。
- 单次查询用[SingleCallSkill](../../skills/skill_base.py)，同一轮成功和失败都会缓存。读取新反馈前需要重新初始化。持续控制参考[底盘速度控制](../../skills/motion/move_chassis_velocity.py)，用`SkillBase`管理进度、完成和取消。超时检查无法中断已阻塞的SDK调用。

在仓库根目录先运行模板自检。

```bash
python3 -m pytest -q -m unit tests/automated/skills/test_custom_skill.py
```

接入后，将[Skill离线测试](../../tests/automated/skills/test_custom_skill.py)在同一目录下另存为`tests/automated/skills/test_read_torso_angle_skill.py`。将导入换成`from skills.state.read_torso_angle import ReadTorsoAngleSkill, ReadTorsoAngleParams`，按上表同步类名。单独运行该测试，检查重复调用、重新初始化、非法输入、失败传播和超时。

内部仓更新`docs_internal/技术索引/04-skills-原子技能.md`的常用技能表，首列按相对`skills/`的路径填写，例如`state/read_torso_angle.py`。人工测试参考`apps/test_internal/skills/get_torso_joint.py`。按实际授权范围补充，手测可能连接设备。

[返回模板总览](../README.md)
