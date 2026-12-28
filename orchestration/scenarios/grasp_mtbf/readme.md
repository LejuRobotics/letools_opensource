# grasp_mtbf — 可配置轮数的搬箱流程

主树用公共 `RepeatUntil` 包装完整单轮流程，当前 [board.json](board.json) 配置 `repeat_count=2`，执行 **2 轮**。将 `repeat_count` 改为需要的轮数：`1` 为单轮，`0` 表示无限循环。主树为 [py_tree.json](py_tree.json)，抓取与放置动作由场景级 [py_tree_child.json](py_tree_child.json) 中的 `pick_one.json` / `place_one.json` 执行。

## 循环配置

- `repeat_count`：非负整数，当前配置 `2`；只计完整单轮子树返回 `SUCCESS` 的次数，不按 tick 或单个动作计数。通过 `max_iterations` 传给装饰器，构树时读取，修改后需重新加载树。
- `mtbf_stop_requested`：默认 `false`；运行时在同一进程的黑板中设为 `true` 请求结束。第一轮前或两轮之间请求停止时不启动下一轮；轮内请求停止则等待本轮结束（`wait_for_child_completion=true`、`check_before_iteration=true`）。仅修改磁盘 board 不会更新已运行的黑板；当前不新增外部停止接口。
- 达到轮数上限或停止条件满足时根返回 `SUCCESS`；任一导航、检测、计算或动作失败则立即返回 `FAILURE`，不自动重试或开始下一轮，失败轮不计数。
- 单轮末尾恢复 `initial` 后才计数；下一轮从 `initial → nav_to_pick` 开始，因此会从放置位置重新导航到抓取位置。每轮重新检测两个 Tag、计算关键点，严格新帧校验仍生效。
- 请求按轮停止不是急停：当前轮仍可能继续导航和动作；失败退出也不自动放箱或恢复。

## 执行顺序

```text
initial → nav_to_pick → pick_observe
  → 可选抓取观察头部姿态 → 抓取 Tag 检测 → ComputeKeyPoints(pick)
  → pick_align → pick_approach → pick → pick_lift
  → nav_to_place
  → 可选放置观察头部姿态 → 放置 Tag 检测 → ComputeKeyPoints(place)
  → place_above → place → place_release → place_retreat
  → initial
```

当前主树和抓取/放置子树已移除 Enter 断点，阶段成功后自动进入下一阶段。

当前主树只有 `nav_to_pick` 和 `nav_to_place` 两个导航节点；每轮末尾恢复 `initial`，若需继续，下一轮的 `nav_to_pick` 返回抓取点。最终停止时不额外导航回抓取点。board 中的 `place_observe` 配置仍保留，但当前主树没有执行这个动作。

所有躯干和双臂动作统一使用公共 `TimedMultiCommand`。**当前没有夹爪开闭节点**；`pick` / `place_release` 仅表示双臂目标阶段，不代表实际夹紧或松开夹爪。

## 观察头部姿态

在 [board.json](board.json) 的 `head_observation_targets` 中填写 `pick` 和 `place` 的 `yaw`、`pitch`，单位为度，然后将 `enable_head_pose` 设为 `true`。默认关闭，角度留空。每轮进入对应的 Tag 检测前，`SetHeadPose` 读取黑板并提交一次目标。发送成功后进入检测，发送失败时结束本轮。

## 修改相机、二维码与场景参数

场景参数核对、相机配置和二维码 ID 及尺寸的调整方法见[识别二维码搬运箱子](../../../docs/05-案例示教/05-识别二维码搬运箱子.md)。

## 关键点规则

场景节点 `ComputeKeyPoints` 输入：

- `phase`：`pick` 或 `place`。
- `tag_xyz`：当前 Tag 的 `[x,y,z]`，运行时从 `pick_tag_xyz` / `place_tag_xyz` 读取。
- `position_offset`：实际目标相对 Tag 的位置偏置，单位米。
- `box_size`：箱子沿 BASE 轴的 `[x,y,z]` 尺寸，单位米；当前公式使用 X/Y 尺寸，不使用箱体 Z 尺寸叠加抓取高度。

令 `target = tag_xyz + position_offset`，阶段偏置为 `(dx, dy, dz)`：

```text
末端 X = target.x + box_size.x / 2 + dx
左臂 Y = target.y + (box_size.y / 2 + dy)
右臂 Y = target.y - (box_size.y / 2 + dy)
末端 Z = target.z + dz
```

阶段偏置集中定义在 [compute_key_points.py](../../nodes/legacy/grasp_mtbf/compute_key_points.py)：

| 阶段 | dx | dy | dz | 含义 |
| --- | ---: | ---: | ---: | --- |
| `pick_align` | -0.15 | 0.15 | 0.00 | 双手张开，在目标后方对齐 |
| `pick_approach` | 0.00 | 0.15 | 0.00 | 保持张开，向前接近 |
| `pick` | 0.00 | 0.00 | 0.00 | 双手进入箱体两侧接触位置 |
| `pick_lift` | -0.15 | 0.00 | 0.15 | 保持间距，抬升并后撤 |
| `place_above` | -0.15 | 0.00 | 0.15 | 到放置位置斜上方 |
| `place` | 0.00 | 0.00 | 0.00 | 前进并下降至放置位置 |
| `place_release` | 0.00 | 0.15 | 0.00 | 双手向两侧打开 |
| `place_retreat` | -0.15 | 0.15 | 0.00 | 保持张开并后撤 |

### 躯干

抓取四阶段统一依据 **`pick` 末端**，放置四阶段统一依据 **`place` 末端**计算。各自计算节点运行时计算一次，各阶段复用同一组躯干命令：

```text
torso_x = 0.12 + 0.5 * (末端 X - 0.6)
torso_z = 1.0 + 0.5 * (末端 Z - 1.0)
yaw = pitch = 0
```

不依据 `pick_align`、`pick_approach`、`pick_lift` 或 `place_above` 的附加偏置改变躯干。

### 欧拉角与时间

[board.json](board.json) 包含八组动作初值和各自的 `<stage>_duration`。初值供构树使用，计算节点运行后覆盖 planner 2 的躯干目标及 planner 6/7 的双臂 XYZ，**保留每组原命令各自的左右臂欧拉角**。

- planner 2：`[x,z,yaw_deg,pitch_deg]`。
- planner 6/7：`[x,y,z,yaw_deg,pitch_deg,roll_deg]`，角度单位为度。
- `TimedMultiCommand` 每次动作初始化重新读取黑板命令，避免使用构树时的旧 XYZ。
- 各阶段默认时间为 3 秒，可分别修改对应 duration。
- 场景把 `focus_ee` 黑板值同时传给 `focus_ee` 和 `focus_z`，每批目标前设置两项焦点。
- 公共运动节点默认 `prepare_arm_control=true`，本场景无需增加前置节点或修改 board：每组躯干/手臂动作发令前调用 `set_arm_control_mode(2)` 并检查切换结果，失败则返回 `FAILURE`，不下发该组运动、不执行后续树动作。模式 0 是保持当前位置，焦点参数不能代替模式准备。
- 模式准备不查询当前模式，不执行模式 1 的物理复位，动作结束后也不自动切回模式 0。连续动作和导航期间是否释放控制由场景安排；当前树未新增释放动作。若外部统一管理模式，可给运动节点设置 `prepare_arm_control=false`；dry-run 不执行模式切换。
- `is_sync` 同步同组 planner 的规划时长。`TimedMultiCommand` 等待控制器返回的 `actual_time`，字段缺失时使用请求时长。实测到位需要另行确认。

## 导航与感知开关

- `navigation_config.enable=false`：跳过导航，原地执行动作。
- `navigation_config.pick_point` / `place_point`：`[x,y,theta]`，位置单位米，航向角单位弧度；当前节点使用 `mode=map`。

## Tag 检测（ROS 1）

抓取与放置各使用一个 `detect_tag` 节点，从 `camera_name` 指定的相机读取图像和内参，按图像采集时间查询相机光学系到 `base_link` 的 TF。默认相机命名空间为 `/camera`。启动前在 `config/apriltag_config.yaml` 的 `standalone_tags` 中填写两个 ID 和各自实测的黑框外边长（m）。无需启动独立的 AprilTag 检测进程。

| 阶段 | 黑板 ID 配置 | 完整结果 | 关键点输入（m） |
| --- | --- | --- | --- |
| 抓取 | `pick_tag_id=[1]` | `pick_tags` | `pick_tag_xyz` |
| 放置 | `place_tag_id=[2]` | `place_tags` | `place_tag_xyz` |

每个阶段只使用一个目标，修改 ID 时保留单元素列表格式。进入节点时清空该阶段的两项输出。`require_fresh_tag=true` 时只接受本阶段开始后采集的图像，零时间戳和未来帧均会被拒绝。默认连续 3 帧中任意两帧的位置相差不超过 0.005 m 才通过，关键点计算直接使用末帧的基座系 XYZ。

- `real_tag_timeout_sec=5.0` 规定连续收不到有效目标的最长秒数。有效新帧会重新计时。持续收到有效帧但位置不稳定时，节点继续等待。
- 同一数值也传给 `max_frame_age_sec`，限制图像和判稳结果的有效期。行为树暂停后再恢复时，若判稳结果已过期，节点返回失败且不写入坐标。
- 默认 `use_virtual_tag=false`、`fallback_to_virtual=false`。超时后本轮失败，后续关键点计算和动作停止，行为树不会自动放箱或复位。
- 干跑或显式开启 `use_virtual_tag` 时，检测节点跳过相机，直接使用 `virtual_tag_pick` 或 `virtual_tag_place`。两者均为 `base_link` 下的 `[x,y,z,yaw,pitch,roll]`，单位 m 和 deg。
- 仿真中可单独开启 `fallback_to_virtual`，先等真实结果，超时后才使用虚拟位姿。标签尺寸仍须配置。配置错误会直接失败。

关闭导航或使用虚拟 Tag 不会在 dry-run 之外禁用躯干/双臂运动；真实硬件执行前仍须检查可达性、碰撞、夹持方案及超时虚拟值的安全性。

## 离线验证与运行

整树 dry-run：

```bash
python3 apps/test_upper_init/run_behavior_tree_json.py \
  --scenario orchestration/scenarios/grasp_mtbf --dry-run --tick-once
```

该入口的 `--tick-once` 只 tick 一次；`repeat_count=1` 时整轮 dry-run 返回 `SUCCESS`，当前配置 `repeat_count=2` 时第一拍完成一轮后返回 `RUNNING`，不表示失败。其他大于 1 或为 0 的配置同样返回 `RUNNING`（停止条件未满足时）。多轮执行由下面的回归测试驱动重复 tick 验证。

回归测试：

```bash
python3 -m pytest -p no:cacheprovider \
  tests/automated/nodes/standalone/test_repeat_until.py \
  tests/automated/nodes/standalone/test_grasp_mtbf.py -q
```

测试覆盖八组 XYZ、左右臂对称关系、Pick/Place 各自共享躯干、独立 Euler 保留、运行时 Tag 更新、非法尺寸、单轮/三轮完整动作顺序、命令读取、时间绑定、每轮拒绝旧 Tag 缓存并重新采集、停止请求的轮边界、第二轮运动失败及检测超时失败时的动作阻断。

实机入口为同一启动命令去掉 `--dry-run --tick-once`，需要已配置的 ROS/SDK 和硬件环境。离线验证通过不代表实机动作或真实感知链路已经验证。
