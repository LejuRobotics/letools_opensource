# instructional_case_05：01 → 04 顺序联测

## 用途与执行顺序

供测试部门在同一次行为树运行中，按顺序执行四个教学案例各一遍。

```text
Sequence(memory=True)
├── instructional_case_01：头部顺序动作与停留
├── WaitSeconds：等待 2 秒
├── instructional_case_02：头部 + 双臂分阶段并行
├── WaitSeconds：等待 2 秒
├── instructional_case_03：每阶段头部 → 躯干位姿 → 双臂关节串行
├── WaitSeconds：等待 2 秒
└── instructional_case_04：头部、躯干/双臂与底盘分阶段并行
```

- 前一个案例根节点返回 `SUCCESS` 后，等待 2 秒再进入下一个；案例或等待节点返回 `FAILURE` 后不进入后续案例。
- 三处间隔复用公共 [WaitSeconds](../../nodes/wait_seconds.py)，`duration_sec=2.0` 直接配置在主树中；等待期间不推进下一案例。共增加 6 秒间隔，首例前和末例后不额外等待；实际切换还受 tick 调度影响。
- 不循环、不自动重试、不跳过失败案例、不在案例之间额外复位。固定等待不等于实测到位检查。
- 共 4 个子树、3 个案例间等待节点，展开后 86 个节点。
- 全程复用同一个硬件适配器。案例之间不会重启控制器，也不会恢复到独立启动时的全部硬件模式。
- `SUCCESS` 是现有节点的执行结果，**不是所有部位实测到位、使能正常或无碰撞的验收证明**；硬件异常只有被节点识别并返回失败时，才能阻断后续案例。

## 文件与配置来源

本目录仅保留三个 JSON 和本 README，无生成脚本或运行前同步步骤。

| 文件 | 作用 |
|---|---|
| [py_tree.json](py_tree.json) | 根顺序树，依次引用 01～04，并在相邻案例间配置 2 秒等待 |
| [py_tree_child.json](py_tree_child.json) | 四个原始案例主树的静态副本，不新增运动逻辑 |
| [board.json](board.json) | 46 个输入参数与 5 个时长输出占位键，按案例加前缀隔离 |
| [README.md](README.md) | 配置、运行和验收说明 |

黑板键与节点标签使用 `case_01__`、`case_02__`、`case_03__`、`case_04__` 前缀。例如：

- `case_02__arm_motion_duration_sec`：case02 手臂各段时长。
- `case_03__torso_left_pose`：case03 的四维躯干位姿目标。
- `case_04__motion_duration_sec`：case04 的多规划器期望时长。

case02/03 的手臂段用 `TimedArmJoint` 提交目标。case03 的躯干段用 `TimedTorsoPose`，规划时长写入 `case_03__timed_torso_pose_actual_time`。case04 的手臂和躯干组合段用 `TimedMultiCommand`。每段由后续的 `WaitSeconds` 读取带案例前缀的规划时长键，并加上 `settle_time`。服务缺少时长字段时，发送节点写入本段请求时长。服务显式返回 null、布尔值、负数或非有限值时，发送节点失败，输出保持 null。`duration_sec` 和 `settle_time` 均须有限且非负。

case03 与 case04 的 `motion_duration_sec`、头部同名参数彼此独立，不能通过修改一个案例的参数改变另一个案例。

### 配置维护

**05 直接读取本目录的三个 JSON，不会在启动时自动重新读取 01～04，也不依赖同步脚本。**

- 调整联测参数：修改本目录 [board.json](board.json) 中对应案例前缀的键。
- 调整案例内部结构：修改 [py_tree_child.json](py_tree_child.json) 中对应子树，保留节点标签和 `READ_BOARD` 键的案例前缀。
- 案例间隔位于 [py_tree.json](py_tree.json) 的三个 `WaitSeconds.duration_sec`，当前均为 `2.0` 秒。
- 若修改原始 01～04 并希望联测保持一致，需手动更新 05 对应的子树和黑板参数；不要直接用无前缀的单项配置覆盖联测配置。目录外的离线回归会比对当前单项与联测副本，帮助发现遗漏。

改完后重启场景生效；先运行下方离线回归和 dry-run，再核对真机条件。

## 测试前核对

真机执行前由现场负责人核对下列条件。

1. 四个单项案例已在本机型号、固件和当前配置下分别验证；尤其要确认从 case02 的 SDK 路径切到 case03 TimedCmd、再从 case03 躯干位姿切到 case04 躯干关节路径的连续过渡。
2. 控制器、ROS 环境和 TF 转发按单项案例运行说明准备完毕。底盘导航服务可用，机器人运动范围清空，有急停监护。 [单项案例运行说明](../../../docs/04-简单案例运行/06-头部顺序动作-instructional_case_01.md#52-仿真或真机)
3. SDK 手臂轨迹使用适配器角度配置 `deg`。`SetHeadPose`、TimedCmd 手臂和躯干目标固定使用度。底盘相对移动的 `theta`、角速度和角度阈值使用弧度制。
4. case03 的躯干是 **planner 2 的 `[x米, z米, yaw度, pitch度]`**，不是四关节角。当前目标为：

   | 目标 | 4D 位姿 |
   |---|---|
   | home / return home | `[0.12, 0.97, 0.0, 0.0]` |
   | left | `[0.16, 1.10, 30.0, 0.0]` |
   | right | `[0.16, 1.10, -30.0, 0.0]` |

5. case04 仍使用 **planner 3 的四关节角**与 planner 8、9 同步下发；其 home 是全零关节目标，不能把它与 case03 的 home 位姿视为同一个经过实测确认的姿态。
6. 确认当前使能、故障和控制模式。case02 第一阶段 `TimedArmJoint` 显式配置 `prepare_arm_control=false`，不切换手臂外部控制模式，需要启动前已满足控制器的外部控制条件；后续 SDK 段会自行管理其控制流。case03 的 `TimedTorsoPose` 和 case04 的 `TimedMultiCommand` 会在提交运动前请求手臂外部模式 2，再设置 `focus_ee=false` 和 `focus_z=false`。
7. case05 没有开关快速模式、清故障或重新使能的步骤。此前残留的快速模式不能因换了场景而假定已清除；按现场流程确认后再执行，不要带着未知状态重跑。

## 执行命令

以下命令均在 LeTools 根目录执行。

本场景沿用 case04 的 `ChassisNavigationMove`。在 `config/app_config.yaml` 或 `--hardware-config` 中设置 `navigation_chassis_backend`，嘉腾填 `jiateng`，玖物填 `jibot`。

### 1. 离线检查（不运动）

```bash
python3 apps/test_upper_init/run_behavior_tree_json.py \
  --scenario orchestration/scenarios/instructional_case_05 \
  --dry-run --tick-once
```

预期看到子树数量 `count=4`，以及：

```text
[apps][dry-run] tick 后根状态: Status.SUCCESS
```

**检查打印的根状态，不只看进程退出码。** 当前 CLI 在 dry-run 根为 `FAILURE` 时也可能以 `0` 退出。dry-run 会跳过真实等待、运动、服务和动力学，不能代替真机验收。

### 2. 真机联测（会运动）

只有完成上面的现场核对后，由操作人员执行：

```bash
python3 apps/test_upper_init/run_behavior_tree_json.py \
  --scenario orchestration/scenarios/instructional_case_05
```

不要使用后台循环自动重跑。异常时按现场急停流程处理；行为树停止或 Python 进程退出并不保证已提交的底盘任务或其他硬件运动已停止。

## 观察与记录

| 顺序 | 应观察的动作 | 重点记录 |
|---|---|---|
| 01 | 左看 → 右看 → 回中 → 抬头 → 低头 → 回中，四次 1 秒停留 | 方向、幅度、停留与实测回中；头部请求成功日志不代表到位 |
| 02 | 双臂零位 → 前伸 → 上举 → 展开 → 零位，分别配合头部动作 | 第 1 阶段 TimedCmd；后 4 段 SDK 两关键帧轨迹；各段默认 3 秒 |
| 03 | home → left → right → home；每阶段头部 → 躯干 → 手臂 | 躯干位姿和手臂各自发令、各自等待；期望时长 3 秒，额外等待 0.5 秒；无跨部位同批发送 |
| 04 | 上身分阶段动作，底盘相对旋转 `+20° → -40° → +20°` | 各任务的到达状态、实际转动和收尾权限 |

case04 的 `ChassisNavigationMove` 按需切到导航模式，按当前后端提交相对移动并轮询任务到达。底盘和上身分支均成功后才进入下一阶段。正常完成后底盘保持导航模式。运行失败或中断时，节点会尝试切回外部控制以停止在途任务。验收时确认实际朝向和最终控制权。

记录运行时间、机器人/固件版本、代码版本及 board 配置、根结果、失败案例/节点、服务错误、实测动作和急停情况。树内标签带案例前缀，子树名为 `instructional_case_01.json`～`instructional_case_04.json`。不要只用“根 SUCCESS”作为测试通过标准。

## 离线回归

```bash
python3 -m pytest orchestration/nodes/tests/test_instructional_case_05.py -q -s
```

离线回归检查单项与子树副本一致、01→04 顺序、案例间等待、参数隔离、失败后的执行顺序，以及 case04 的控制权切换、底盘到达和正常完成后的导航模式。等待时序用模拟时钟验证，运动使用模拟硬件。

## 单项案例说明

- [case01：头部顺序动作](../instructional_case_01/README.md)
- [case02：手臂与头部分阶段并行](../instructional_case_02/README.md)
- [case03：头部、躯干位姿与手臂串行](../instructional_case_03/README.md)
- [case04：头手躯干与底盘并行](../instructional_case_04/README.md)
