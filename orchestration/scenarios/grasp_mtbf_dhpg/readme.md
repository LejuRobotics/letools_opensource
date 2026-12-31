# grasp_mtbf_dhpg 大寰夹爪搬箱

每轮先执行初始姿势，再导航到抓取点。抓取观察姿势与头部姿势并行提交，随后识别抓取 Tag。开爪与抓取对齐并行，完成后继续执行抓取关键点。到抓取点后，闭爪与上提并行。上提后沿底盘自身 X 轴后撤 0.5 m，再计算持箱目标。随后开始导航到放置点，同时先执行持箱目标，再调整躯干。两条分支均完成后，并行提交放置观察姿势与头部姿势，随后识别放置 Tag，执行放置关键点。放置开爪目标发布后等待 1.5 秒，再移开双臂并恢复初始姿势。下一轮开始时再导航到抓取点。

底盘使用公共 `MoveChassis`。场景内的 `DhpgComputeKeyPoints` 按深圳工位的阶段偏置计算抓放关键点，上提增加 0.25 m，放置松爪和退臂时每侧外展增加 0.25 m。双臂和躯干使用公共定时运动节点。

两处观察均使用 `TimedTorsoPose` 与 `SetHeadPose`。抓取观察的头部 yaw 为 0°、pitch 为 20°，放置观察的 yaw 和 pitch 均为 0°。头部目标提交成功且躯干目标的规划时长结束后，行为树进入感知。场景中的躯干与双臂定时动作从黑板读取 `desire_time`，默认在控制器受理命令后按 `actual_time` 非阻塞等待。时长字段缺失时使用请求值。时长结束后进入下一步，实测到位需要另外验收。

`SetDhpgPos` 从黑板 `dhpg_positions` 读取左右夹爪目标。该配置沿用旧 DHJZ 场景的 0 全开、100 闭合，速度和夹持力使用下位机协议默认值，各为 50%。节点在目标发布成功后完成。`GetDhpgState` 可独立读取反馈快照。

持箱目标复制本轮 `pick_lift`，请求时长为 `hold_duration`。第一段规划时长结束后，`keep_arm_joints` 读取一次双臂关节反馈，按左 7、右 7 的顺序写入 `hold_arm_joints`（度）。`DhpgComputeKeyPoints` 将 `hold_torso_pose` 与这组关节角组装为 `hold_torso`。`move_to_hold_torso` 通过规划器 2、8、9 一次提交，请求时长为 `hold_torso_duration`。反馈读取失败或关节角无效时，子树失败并停止后续下发。

持箱和放置观察沿用公共定时节点的默认行为，提交前请求手臂模式 2。干跑时 `hold_arm_joints` 保持为空，仅用 `initial` 中的双臂目标校验组合指令结构。

`TimedMultiCommand` 的规划同步使用黑板 `is_sync`。配置了末端焦点和 Z 焦点的动作共用黑板 `focus_ee`。

[场景黑板](board.json) 配置了深圳工位的导航点、箱体尺寸和抓放偏置。当前导航已启用，地图航向按 `MoveChassis` 接口使用度。将 `navigation_config.enable` 设为 `false` 只跳过去抓取点、相对后撤和去放置点。**关闭搬箱导航后，底盘仍可能自主回桩。** 如需同时禁用回充，请将 `charge_config.enable` 也设为 `false`。固定末端角从黑板中各阶段的模板读取。场景继承公共硬件配置。

`repeat_count` 控制完成轮数，当前为 0，表示持续运行。运行中将同一进程里的黑板 `mtbf_stop_requested` 置为 `true`，当前轮结束后停止。首轮前已为 `true` 时直接结束。

## 放箱后自动回充

每次放箱、退臂并恢复初始姿势后，行为树只执行一个 `ChargeChassis` 节点。它只读取 `charge_config` 中的回充参数。将 `charge_config.enable` 设为 `false` 可跳过电量检查和回充，不影响搬箱导航。

1. 节点内部复用 `GetChassisBatterySkill`，等待本次查询开始后的首帧有效 `/battery` 电量，保留小数。10 秒内没有新电量或读数无效时返回失败，不发起回充。
2. 输入 `chassis_battery_low` 从 `charge_config.low_battery_pct` 读取。默认 29.9% 会回充，30% 会跳过。跳过时直接成功，不预检、不切换控制模式。
3. 只有低于阈值才预检，确认或切换到底盘内部导航模式 `0`，再提交一次回充请求。电量回升到阈值后继续等待自动退桩，期间不重复放箱、回充或发送导航目标。

节点只写入黑板 `chassis_status`。如需单独查询电量，其他场景仍可调用 `GetChassisBattery` 读取 `chassis_battery`。

| `chassis_status` | 含义 |
| --- | --- |
| `UNKNOWN` | 等待新电量，或节点被禁用、干跑、因正常停止而跳过 |
| `NOT_REQUIRED` | 电量达到或超过阈值，本轮无需回充 |
| `DOCKING` | 回充请求已受理，等待确认开始充电 |
| `CHARGING` | 已确认开始充电，等待底盘结束充电 |
| `UNDOCKING` | 已观测到退桩，等待确认离桩停稳 |
| `UNDOCKED` | 已确认离桩停稳，允许结束本轮 |
| `FAILED` | 电量查询、预检或执行失败，超时或任务被强制中断 |

底盘自行退桩，目前没有独立的退桩完成信号。场景联合检查 `/battery`、`/jaten_behavior_manager/robot_state` 和 `/driver_base/bms`。嘉腾 `/battery.status` 的优先级为 `2 > 1 > 3`。`0` 表示未知，`4` 已废弃。现场需核对以下反馈顺序和电流符号。

1. 回充请求受理后，连续两帧电池状态为 `1`，且底盘反馈 `start_charge=true`、`is_moving=false` 时确认开始充电。
2. 本轮充电后首次达到 100%（`/battery.percentage=100`）或收到退出充电状态（`status=2`）即开始退桩计时。电量回落至 99% 或恢复充电都不重置计时。满电后仍在充电时保持 `CHARGING`。
3. 收到 `status=2` 后进入 `UNDOCKING`。若漏收该状态，本轮满电后观察到底盘移动且状态转为 `3` 也可进入此阶段。单独收到 `3` 只表明未充电。
4. 本轮必须到过 100%。在 `start_charge=false` 期间须连续两帧移动，随后连续两帧静止。停稳后还需连续两帧电量超过 80%、电流为负且状态为 `3`。80% 仅用于复核离桩时的电量。第一帧放电反馈须在最后一次确认移动后 3 秒内到达。
5. 确认退桩停稳后立即结束本轮。若循环继续，下一轮才会执行 `nav_to_pick`。场景不下发退桩指令，无法确认离桩时不会搬下一箱。

| [board.json](board.json) 中的参数 | 默认值 | 用途 |
| --- | --- | --- |
| `charge_config.enable` | `true` | 独立控制放箱后的电量检查和自动回充 |
| `charge_config.low_battery_pct` | `30.0` | 传给 `chassis_battery_low` 的百分比阈值，范围为 0 到 100（含两端） |
| `charge_config.dock_timeout` | `300.0` 秒 | 回充请求受理到确认开始充电的时限 |
| `charge_config.undock_timeout` | `300.0` 秒 | 从首次满电或收到退出充电状态到确认离桩停稳的时限，按先发生者计时 |

嘉腾在预检与回充期间检查 `/driver_base/bms`（`leju_mobile_base_msgs/BMS`）。`error_code` 非零立即失败。短时断流不允许确认退桩，连续 10 秒无有效 BMS 反馈则失败。充电本身不限时，确认开始充电后连续 10 秒无有效联合反馈也会失败。其他品牌在切换控制权和下发回充前预检失败。

正常停止沿用外层 `RepeatUntil` 的 `mtbf_stop_requested`。如果回充尚未发起，节点跳过查询或结束等待，不提交回充请求。如果底盘已受理回充，外层循环等到退桩停稳后退出，不再前往下一轮抓取点。执行失败时场景返回失败。强制中断时，确认开始充电前会尝试停止在途回桩导航，确认后只释放反馈订阅。

## 干跑

在仓库根目录运行干跑。

```bash
python3 apps/test_upper_init/run_behavior_tree_json.py \
  --scenario orchestration/scenarios/grasp_mtbf_dhpg --dry-run --tick-once
```

当前配置下单次 tick 完成一轮，根节点继续处于 `RUNNING`。

## Tag 检测（ROS 1）

抓取与放置各使用一个 `detect_tag` 节点，从 `camera_name` 指定的相机读取图像和内参，按图像采集时间查询相机光学系到 `base_link` 的 TF。默认相机命名空间为 `/camera`。启动前在 `config/apriltag_config.yaml` 的 `standalone_tags` 中填写两个 ID 和各自实测的黑框外边长（m）。无需启动独立的 AprilTag 检测进程。

| 阶段 | 黑板 ID 配置 | 完整结果 | 关键点输入（m） |
| --- | --- | --- | --- |
| 抓取 | `pick_tag_id=[0]` | `pick_tags` | `pick_tag_xyz` |
| 放置 | `place_tag_id=[6]` | `place_tags` | `place_tag_xyz` |

每个阶段只使用一个目标，修改 ID 时保留单元素列表格式。进入节点时清空该阶段的两项输出。`require_fresh_tag=true` 时只接受本阶段开始后采集的图像，零时间戳和未来帧均会被拒绝。默认连续 3 帧中任意两帧的位置相差不超过 0.005 m 才通过，关键点计算直接使用末帧的基座系 XYZ。

- `real_tag_timeout_sec=3.0` 规定连续收不到有效目标的最长秒数。有效新帧会重新计时。持续收到有效帧但位置不稳定时，节点继续等待。
- 同一数值也传给 `max_frame_age_sec`，限制图像和判稳结果的有效期。行为树暂停后再恢复时，若判稳结果已过期，节点返回失败且不写入坐标。
- 默认 `use_virtual_tag=false`、`fallback_to_virtual=false`。超时后本轮失败，后续关键点计算和动作停止，行为树不会自动放箱或复位。
- 干跑或显式开启 `use_virtual_tag` 时，检测节点跳过相机，直接使用 `virtual_tag_pick` 或 `virtual_tag_place`。两者均为 `base_link` 下的 `[x,y,z,yaw,pitch,roll]`，单位 m 和 deg。
- 仿真中可单独开启 `fallback_to_virtual`，先等真实结果，超时后才使用虚拟位姿。标签尺寸仍须配置。配置错误会直接失败。

仅在仿真中开启虚拟目标。干跑以外的虚拟模式仍会执行后续的导航、夹爪和双臂动作。

## 排查真实 Tag 超时

抓取阶段在日志中搜索 `[detect_pick_tag]` 和 `target=[0]`，放置阶段搜索 `[detect_place_tag]` 和 `target=[6]`。如已更换标签，请按当前 ID 查询。默认启用新帧校验时，等待约一秒后的首次 tick 会记录一次检测状态，超时日志会给出最后的等待原因。

| 日志线索 | 优先检查 |
| --- | --- |
| 标签配置错误 | 核对目标 ID、标签家族和实测边长。 |
| 缺少图像或内参 | 核对相机是否启用，`camera_name` 下的 `color/image_raw` 和 `color/camera_info` 是否可用。 |
| 等待本阶段新帧 | 比较图像时间戳与 ROS 时钟，检查图像是否持续更新。 |
| TF 查询失败 | 检查图像采集时刻相机光学系到 `base_link` 的变换。 |
| 未检出目标或判稳计数反复重置 | 检查标签 ID、遮挡、图像清晰度、帧序号连续性和相机是否仍在运动。 |
