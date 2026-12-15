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
