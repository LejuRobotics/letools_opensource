# instructional_case_04：头、手、躯干与底盘并行动作

本案例在四个阶段中下发头部 SDK 目标和 TimedCmd **planner `3/8/9`** 组合请求，
并在阶段 2–4 使用 `ChassisNavigationMove` 执行底盘相对旋转。它与当前 case03 的
“头部 → planner 2 躯干位姿 → 14D 双臂目标”串行结构不同，不能共用躯干命令格式。

所有命令在仓库根目录执行。先 dry-run，再由测试人员确认真机条件。带底盘运动的验证需要环境提供导航服务。

## 树结构与控制权

```text
Sequence(four_head_arm_torso_chassis_phases, memory=true)
├── Parallel：头回正 + 双臂/躯干关节归零
├── Parallel：头左转 + 底盘相对左转 + 双臂/躯干左向目标
├── Parallel：头右转 + 底盘相对右转 + 双臂/躯干右向目标
└── Parallel：头回正 + 底盘相对回正 + 双臂/躯干关节归零
```

共 **24 个节点**。四个 `Parallel` 阶段按顺序执行，每个阶段都需等所有分支成功。

阶段 2 首次执行 `ChassisNavigationMove` 时会检查底盘控制权，处于外部控制模式时先切到导航模式。
切换失败会使本阶段失败。同一阶段的上身分支仍可能在同一拍下发动作。
全部阶段正常完成后，底盘保持导航模式。

## 阶段内顺序与返回语义

阶段 1 只有头部和 TimedCmd 节点；阶段 2–4 按以下顺序 tick：

```text
SetHeadPose
ChassisNavigationMove
Sequence(TimedMultiCommand, WaitSeconds)
```

头部节点提交目标。底盘节点先确认导航权限，必要时请求切换，再调用 `/move_base/base_move`，
使用返回的 `task_id` 轮询 `/move_base/check_arrived`。
`TimedMultiCommand` 在同阶段并行提交双臂与躯干目标，`WaitSeconds` 读取 `actual_time` 并加上 0.5 秒。
缺少时长字段时使用 `motion_duration_sec`。底盘报告到达且上身分支结束后，才进入下一阶段。

## 底盘相对运动

`ChassisNavigationMove` 以 `mode=relative` 从 `board.json` 读取各阶段的 `command`。
格式为 `[x, y, theta]`，前两项是本体坐标系相对位移（米），第三项是相对当前朝向的旋转增量（弧度）。

| 阶段 | 黑板键 | `command` | 理想累计朝向变化 |
|---|---|---|---:|
| 1 | — | — | 0° |
| 2 | `base_turn_left_command` | `[0.0, 0.0, 0.349066]` | +20° |
| 3 | `base_turn_right_command` | `[0.0, 0.0, -0.698132]` | -20° |
| 4 | `base_return_center_command` | `[0.0, 0.0, 0.349066]` | 0° |

角速度 `0.35 rad/s` 和角度阈值 `0.05 rad` 由 `board.json` 配置。场景保留原有的避障
设置 `false`、线速度 `0.15 m/s` 和位置到达阈值 `0.08 m`。
到达查询失败、超时或运行中断时，节点会尝试切回外部控制以停止尚未完成的底盘任务。
表中的累计角度是命令增量之和，现场仍需观察实际朝向。

## 头、手和躯干参数

`TimedMultiCommand` 的每个命令组都包含：

| planner | 内容 | 维度与单位 |
|---:|---|---|
| `3` | 下肢/躯干关节角 | 4D，度 |
| `8` | 左臂关节角 | 7D，度 |
| `9` | 右臂关节角 | 7D，度 |

| 阶段 | board 命令组 | 头部 `[yaw, pitch]`（度） | 左/右臂各自 `[J0..J6]`（度） | 躯干 `[j0..j3]`（度） |
|---|---|---|---|---|
| 1 | `home_commands` | `[0, 0]` | `[0, 0, 0, 0, 0, 0, 0]` | `[0, 0, 0, 0]` |
| 2 | `forward_and_left_commands` | `[20, 0]` | `[0, 0, 0, -90, 0, 30, 0]` | `[29.00, -41.11, 32.21, 20]` |
| 3 | `forward_and_right_commands` | `[-20, 0]` | `[0, 0, 0, -90, 0, -30, 0]` | `[29.00, -41.11, 32.21, -20]` |
| 4 | `home_commands` | `[0, 0]` | `[0, 0, 0, 0, 0, 0, 0]` | `[0, 0, 0, 0]` |

组合目标固定使用度。
`motion_duration_sec=3.0` 是期望规划时长。节点默认 `is_sync=true` 请求三个 planner
同步规划，但不证明实际同时到位；默认 `settle_time=0.5`。

默认 `prepare_arm_control=true` 在每次请求前调用 `set_arm_control_mode(2)`，随后
设置 `focus_ee=false`、`focus_z=false`；任一步失败则不下发该节点的 TimedCmd。
已产生的副作用不回滚，结束不切回手臂模式 0、不恢复原焦点、不复位。

## 运行与验收

本场景使用 `ChassisNavigationMove`。在 `config/app_config.yaml` 或 `--hardware-config` 中设置 `navigation_chassis_backend`，嘉腾填 `jiateng`，玖物填 `jibot`。

```bash
python3 apps/test_upper_init/run_behavior_tree_json.py \
  --scenario orchestration/scenarios/instructional_case_04 \
  --dry-run --tick-once
```

核对场景路径、根节点 `four_head_arm_torso_chassis_phases` 和
`tick 后根状态: Status.SUCCESS`，不能只看退出码（当前 dry-run 根失败也可能退出 0）。
dry-run 只验证树能加载和执行离线分支。

真机需先按 [执行命令](../../../docs/04-简单案例运行/02-执行命令.md) 准备控制器、ROS/TF、
SDK、TimedCmd 及模式/焦点服务，确认底盘的 `/move_base/base_move` 和 `/move_base/check_arrived`
可用、底盘权限可读取和切换、无其他在途任务。清空机器人四周和头/臂/躯干运动范围，核对限位并安排急停监护后，
由测试人员运行：

```bash
python3 apps/test_upper_init/run_behavior_tree_json.py \
  --scenario orchestration/scenarios/instructional_case_04
```

验收记录三个底盘任务的提交和到达状态、实际姿态以及最终控制权。失败或中断后，
现场确认底盘停止和控制权限。

[case05：01→04 顺序联测](../instructional_case_05/README.md) 会复用本场景，相邻案例间各用公共 `WaitSeconds` 等待 2 秒。

## 文件

| 文件 | 用途 |
|---|---|
| `py_tree.json` | 四阶段顺序主树及各阶段的并行动作 |
| `py_tree_child.json` | 空子树集合 |
| `board.json` | 头部角度、planner `3/8/9` 命令组和底盘相对运动参数 |
