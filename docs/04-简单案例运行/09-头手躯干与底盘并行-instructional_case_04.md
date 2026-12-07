# 09 头手躯干与底盘并行-instructional_case_04

[返回文档首页](../README.md) · [04-简单案例运行](../04-简单案例运行/) · [03-接口详细文档](../03-接口详细文档/)

本文中的相对路径一律相对 **LeTools 仓库根目录**；各命令需在仓库根目录下执行。

**难度**：⭐⭐⭐

**适合读者**：了解 [08-头手躯干串行](08-头手躯干串行-instructional_case_03.md)，想了解多 planner 同请求与底盘导航并行编排的人。

**前置知识**：`Parallel` 的执行顺序（见 [07](07-手臂与头部并行-instructional_case_02.md)）、`TimedMultiCommand`（见 [节点清单](../03-接口详细文档/11-节点清单.md#811-timedmulticommand)）。

**核心概念**为四阶段顺序执行。每个底盘分支在提交任务前按需切换到导航模式，并按任务状态确认到达。

**学习目标**：

1. 看懂根序列与四个并行阶段的结构；
2. 理解底盘节点为什么要排在 `TimedMultiCommand` 前面；
3. 理解底盘分支如何按任务 ID 等待到达。

**由简到难进阶路线**：[08](08-头手躯干串行-instructional_case_03.md)（头部 + 双臂 + 躯干）→ **本篇**（加入底盘）→ [10](10-搬箱场景-grasp_mtbf.md)（导航、识别、抓取、放置的完整链路）。

---

## 一、场景定位

| 维度 | 值 |
|------|----|
| 场景目录 | `orchestration/scenarios/instructional_case_04/` |
| 主树 | `py_tree.json`，根 `Sequence(four_head_arm_torso_chassis_phases)`，共 **24 个节点** |
| 子树 | `py_tree_child.json` 为空集合，本案例不使用子树 |
| 黑板 | `board.json` 包含独立的头部角度、planner `3/8/9` 命令组和底盘相对运动参数 |
| 硬件配置 | 从 `config/app_config.yaml` 读取 `navigation_chassis_backend`，嘉腾选 `jiateng`，JiBot 选 `jibot`。可用 `--hardware-config` 覆盖 |
| 运动部位 | 头部、双臂、下肢 / 躯干、底盘 |
| 运行环境 | 干跑、**真机（嘉腾或 JiBot 底盘）**。实机运行需要所选后端的导航服务 |

---

## 二、树结构

```text
Sequence(four_head_arm_torso_chassis_phases)  memory=true
├── Parallel(phase_1_home)         头回正 + 双臂 / 躯干归零
├── Parallel(phase_2_turn_left)    头左转 + 底盘相对左转 + 双臂 / 躯干左向姿态
├── Parallel(phase_3_turn_right)   头右转 + 底盘相对右转 + 双臂 / 躯干右向姿态
└── Parallel(phase_4_return_home)  头回正 + 底盘相对回正 + 双臂 / 躯干回零
```

### 导航模式与任务结束

- 阶段 2 首次执行 `ChassisNavigationMove` 时读取底盘控制权。若处于外部控制模式，节点通过所选后端切换到导航模式，再提交任务。后续阶段提交前也会读取控制权。
- 读取或切换失败时，底盘节点会使当前阶段失败。同一拍仍可能执行其他并行分支。
- 正常完成后底盘处于导航模式。在途任务被中止或查询失败时，底盘节点尝试切到外部控制模式以停止导航。中断后现场核对控制权及任务状态。

### 阶段内：子节点顺序

有底盘动作的阶段按以下顺序排列：

```text
SetHeadPose           下发头部目标后立即返回
ChassisNavigationMove       提交相对导航任务并轮询到达
Sequence                    上身动作分支
  ├─ TimedMultiCommand      提交手臂与躯干目标
  └─ WaitSeconds            等待规划时长和额外停留
```

`Parallel` 依次 tick 子节点，头部、底盘和上身物理运动可以重叠。上身分支按 `actual_time + settle_time` 等待。有底盘动作的阶段还要等导航后端报告到达，所有分支成功后进入下一阶段。

---

## 三、底盘相对运动

`ChassisNavigationMove` 使用 `mode=relative`，各阶段从黑板读取 `command=[x, y, theta]`。`x`、`y` 是相对当前本体坐标系的位移（米），`theta` 是相对当前朝向的旋转量（**弧度**）。

| 阶段 | 相对 `theta`（rad） | 约合角度 | 理想累计朝向变化 |
|---|---:|---:|---:|
| 1：初始归零 | 不下发底盘任务 | 0° | 0° |
| 2：向左 | `+0.349066` | +20° | +20° |
| 3：向右 | `-0.698132` | -40° | -20° |
| 4：回正 | `+0.349066` | +20° | 0° |

本案例默认请求原地旋转（`x = y = 0`）。三次增量的目标总和为零，实际回正姿态由现场测量确认。

底盘参数（`board.json`）：

| 黑板键 | 默认值 | 说明 |
|---|---:|---|
| `base_turn_left_command` | `[0.0, 0.0, 0.349066]` | 阶段 2 向左 |
| `base_turn_right_command` | `[0.0, 0.0, -0.698132]` | 阶段 3 向右 |
| `base_return_center_command` | `[0.0, 0.0, 0.349066]` | 阶段 4 回正 |
| `base_angular_velocity_rad_s` | `0.35` | 角速度（rad/s） |
| `base_angle_threshold_rad` | `0.05` | 角度到达阈值（rad） |

### 到达判定

`ChassisNavigationMove` 确认导航模式后提交任务，并使用返回的 `task_id` 查询到达。查询失败或等待超时会让该阶段失败。最大一段按 `0.698132 / 0.35` 粗算约 2 秒，估算未含加减速和导航调度开销。上身分支的定时等待和底盘到达查询各自独立。

### 不要和 TimedCmd 底盘 planner 混淆

| 接口 | 是否使用 planner 编号 | 运动含义 | 角度单位 |
|---|---|---|---|
| `ChassisNavigationMove`（`mode=relative`） | 否 | 底盘相对当前位姿运动 | 弧度 |
| `send_timed_multi_commands()` 的 planner `0` | 是 | TimedCmd 世界坐标系底盘目标 | 随 `angle_unit`，默认度 |
| `send_timed_multi_commands()` 的 planner `1` | 是 | TimedCmd 本体坐标系底盘目标 | 随 `angle_unit`，默认度 |

---

## 四、头、手和躯干动作

本案例的 `TimedMultiCommand` 一次提交 planner `3`（4D 下肢/躯干关节角）、`8`（7D 左臂）、`9`（7D 右臂）。三组 board 键依次为 `home_commands`、`forward_and_left_commands`、`forward_and_right_commands`，阶段 4 复用 `home_commands`。

`motion_duration_sec=3.0` 是期望规划时长，`is_sync=true` 请求同组 planner 同步规划。`WaitSeconds` 等待服务返回的 `actual_time` 再加 0.5 秒，缺少时长字段时使用请求时长。提交前先切手臂模式 2，再设 `focus_ee=false` 和 `focus_z=false`。任一步失败时终止该分支。组合目标固定使用度。

| 阶段 | 头部 `[yaw, pitch]`（度） | 左 / 右臂 `[J0..J6]`（度） | 下肢 / 躯干 `[j0..j3]`（度） |
|---|---|---|---|
| 1 | `[0, 0]` | `[0, 0, 0, 0, 0, 0, 0]` | `[0, 0, 0, 0]` |
| 2 | `[20, 0]` | `[0, 0, 0, -90, 0, 30, 0]` | `[29.00, -41.11, 32.21, 20]` |
| 3 | `[-20, 0]` | `[0, 0, 0, -90, 0, -30, 0]` | `[29.00, -41.11, 32.21, -20]` |
| 4 | `[0, 0]` | `[0, 0, 0, 0, 0, 0, 0]` | `[0, 0, 0, 0]` |

---

## 五、运行

### 5.1 干跑

```bash
python3 apps/test_upper_init/run_behavior_tree_json.py \
  --scenario orchestration/scenarios/instructional_case_04 \
  --dry-run --tick-once
```

预期输出（关键行）：

```text
[apps][dry-run] 已加载树，根节点: four_head_arm_torso_chassis_phases
[apps][dry-run] tick 后根状态: Status.SUCCESS
```

dry-run 只覆盖加载及无硬件分支；当前根失败时也可能退出 0，应看根状态而不是只看退出码。它不能验证到达、权限、可达性或碰撞。

### 5.2 真机

1. 在 `config/app_config.yaml` 中将 `navigation_chassis_backend` 设为实机对应的值（嘉腾 `jiateng`，JiBot `jibot`），也可通过 `--hardware-config` 覆盖。确认 `/move_base/base_move`、`/move_base/check_arrived`、控制权读取和切换、TimedCmd 及模式和焦点服务可用，现场确认控制权和在途任务。
2. 下位机启动真机控制器，宿主机按 [02-执行命令 · 运行前环境准备](02-执行命令.md#运行前环境准备仿真与真机共用) 准备终端，并确认 TF 转发已启动；
3. 运行：

```bash
python3 apps/test_upper_init/run_behavior_tree_json.py \
  --scenario orchestration/scenarios/instructional_case_04
```

> ⚠️ **真机**：运行前按 [02-执行命令 · 真机运行前安全检查](02-执行命令.md#真机运行前安全检查) 逐项确认。本案例关闭底盘避障，底盘会原地左右旋转，同时头部、双臂和躯干运动。确认机器人四周及各部位的完整运动范围内没有人员、线缆或障碍物。

---

## 六、验证方式

| 层次 | 判据 |
|------|------|
| 加载 | 干跑打印 `根节点: four_head_arm_torso_chassis_phases` |
| 单拍 tick | `tick 后根状态: Status.SUCCESS` |
| 程序结果 | 正式运行退出码 0 表示行为树成功，三个底盘任务均已由导航后端报告到达 |
| 真机验收 | 记录每个任务的实际到达、头/臂/躯干反馈和最终朝向，并核对底盘权限、手臂模式与焦点 |
| 排查 | 只看到 TimedCmd 日志、看不到 `/move_base/base_move` 时，先确认实际加载的场景路径是 `instructional_case_04` |

---

## 七、动手改一改

| 改什么 | 怎么改 | 注意 |
|---|---|---|
| 转得更慢 | `base_angular_velocity_rad_s` 改为 `0.25` | 40° 按匀速粗算约 2.8 秒，不是到达时限；必须另验任务状态 |
| 转得更大 | 三个 `theta` 同比例放大，保持总和为零 | 和为零也不保证回正；重新核对场地、时序与到达证据（见第三节） |
| 加一点平移 | 将三条命令的 `x` 分量改为现场确认的非零位移 | 阶段 2–4 各带一次平移。相对坐标随朝向变化，需要核对累计路径 |

---

## 八、下一步

- [case05：01→04 顺序联测](../../orchestration/scenarios/instructional_case_05/README.md) 复用本案例的底盘模式切换和到达查询，相邻案例间用公共 `WaitSeconds` 等待 2 秒。
- [10-搬箱场景-grasp_mtbf](10-搬箱场景-grasp_mtbf.md)：导航、识别、抓取、搬运、放置的完整链路
- [`03-adapters-硬件适配层`](../03-接口详细文档/03-adapters-硬件适配层.md)：标准导航接口与底盘后端
