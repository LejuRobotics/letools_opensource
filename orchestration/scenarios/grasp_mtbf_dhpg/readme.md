# grasp_mtbf_dhpg 大寰夹爪搬箱

每轮先执行初始姿势，再导航到抓取点。抓取观察姿势与头部姿势并行提交，随后识别抓取 Tag。开爪与抓取对齐并行，完成后继续执行抓取关键点。到抓取点后，闭爪与上提并行。上提后沿底盘自身 X 轴后撤 0.5 m，再计算持箱目标。随后开始导航到放置点，同时先执行持箱目标，再调整躯干。两条分支均完成后，并行提交放置观察姿势与头部姿势，随后识别放置 Tag，执行放置关键点。放置开爪目标发布后等待 1.5 秒，再移开双臂并恢复初始姿势。下一轮开始时再导航到抓取点。

感知使用公共相机和 AprilTag 配置，通过 `NodePercep` 和 `NodeWaitForBlackboard` 等待新检测结果。底盘使用公共 `MoveChassis`。场景内的 `DhpgComputeKeyPoints` 按深圳工位的阶段偏置计算抓放关键点，上提增加 0.25 m，放置松爪和退臂时每侧外展增加 0.25 m。双臂和躯干使用公共定时运动节点。

`NodeWaitForBlackboard` 把本轮选中的目标坐标写入 `pick_tag_xyz` 或 `place_tag_xyz`，供关键点计算读取。抓取和放置的 ID 分别由 `pick_tag_id` 和 `place_tag_id` 配置，默认是 0 和 6。

两处观察均使用 `TimedTorsoPose` 与 `SetHeadPose`。抓取观察的头部 yaw 为 0°、pitch 为 20°，放置观察的 yaw 和 pitch 均为 0°。头部目标提交成功且躯干目标的规划时长结束后，行为树进入感知。场景中的躯干与双臂定时动作从黑板读取 `desire_time`，默认在控制器受理命令后按 `actual_time` 非阻塞等待。时长字段缺失时使用请求值。时长结束后进入下一步，实测到位需要另外验收。

`SetDhpgPos` 从黑板 `dhpg_positions` 读取左右夹爪目标。该配置沿用旧 DHJZ 场景的 0 全开、100 闭合，速度和夹持力使用下位机协议默认值，各为 50%。节点在目标发布成功后完成。`GetDhpgState` 可独立读取反馈快照。

持箱目标复制本轮 `pick_lift`，请求时长为 `hold_duration`。第一段规划时长结束后，`keep_arm_joints` 读取一次双臂关节反馈，按左 7、右 7 的顺序写入 `hold_arm_joints`（度）。`DhpgComputeKeyPoints` 将 `hold_torso_pose` 与这组关节角组装为 `hold_torso`。`move_to_hold_torso` 通过规划器 2、8、9 一次提交，请求时长为 `hold_torso_duration`。反馈读取失败或关节角无效时，子树失败并停止后续下发。

持箱和放置观察沿用公共定时节点的默认行为，提交前请求手臂模式 2。干跑时 `hold_arm_joints` 保持为空，仅用 `initial` 中的双臂目标校验组合指令结构。

`TimedMultiCommand` 的规划同步使用黑板 `is_sync`。配置了末端焦点和 Z 焦点的动作共用黑板 `focus_ee`。

[场景黑板](board.json) 配置了深圳工位的导航点、箱体尺寸和抓放偏置。当前导航已启用，地图航向按 `MoveChassis` 接口使用度。将 `navigation_config.enable` 设为 `false` 可以跳过去抓取点、相对后撤和去放置点。固定末端角从黑板中各阶段的模板读取。场景继承公共硬件配置，公版相机配置需要启用 AprilTag，场景的 `tag_ids` 和公共检测配置均需包含所选的抓取与放置 ID。

`repeat_count` 控制完成轮数，当前为 0，表示持续运行。运行中将同一进程里的黑板 `mtbf_stop_requested` 置为 `true`，当前轮结束后停止。首轮前已为 `true` 时直接结束。

在仓库根目录运行干跑。

```bash
python3 apps/test_upper_init/run_behavior_tree_json.py \
  --scenario orchestration/scenarios/grasp_mtbf_dhpg --dry-run --tick-once
```

当前配置下单次 tick 完成一轮，根节点继续处于 `RUNNING`。

## 排查真实 Tag 超时（ROS 1）

在日志中搜索 `[Tag诊断]`。抓取看 `detect_pick_tag`，放置看 `detect_place_tag`，`target` 是本轮目标 ID。场景用 `diagnostic_tag_id` 给这两个 `NodePercep` 节点开启诊断，分别读取 `pick_tag_id` 和 `place_tag_id`。移除此参数即可关闭。干跑和虚拟 Tag 模式不会订阅话题。

进入节点时先核对目标 ID，等待约 1 秒后提示一次，感知启动失败或并行等待超时时再记录最新状态。场景的 3 秒等待包含感知启动耗时。感知启动本身会同步等待首条转换后消息，最多 5 秒，期间行为树无法继续 tick，独立计时器仍可输出诊断。

| 日志线索 | 优先检查 |
| --- | --- |
| RGB 话题无近期消息 | 查看头部相机驱动和 `head_camera_namespace`。这里记录的是本进程收到的彩色图像，不能仅据此认定相机掉线。 |
| 有 RGB，内参或原始检测无近期消息 | 检查同一相机的 `color/camera_info`、图像和内参时间戳是否匹配，以及 AprilTag 进程。 |
| `/tag_detections` 有消息，`/robot_tag_info` 无近期消息，或只有前者出现过目标 | 检查 `ar_control`、订阅启动时序和相机到 `base_link` 的 TF。 |
| 检测消息仍在更新，未输出目标 ID | 检查节点启动时是否有 ID 配置告警，再检查标签家族、可见范围和遮挡。 |
| 转换后已收到目标，等待仍超时 | 检查是否写入黑板，对比目标采集时间 `stamp` 和当前 ROS 时间 `ros_now`，再看坐标是否有效 `xyz_valid`。 |

`age` 是距上次本地收到消息的秒数，达到 1 秒时日志提示可能停更。`n` 是节点本轮收到的消息数，检测消息包括空数组，`ids` 汇总本轮出现过的 ID。话题名随部署配置变化。节点退出时注销诊断监听，原有超时和虚拟目标策略保持不变。
