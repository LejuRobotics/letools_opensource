# refactored_sdk 原子技能集合

从测试脚本抽取的原子技能，基于 `IHardware` 组合发令和模式准备；具体副作用以各技能参数为准。

路径基准：技能清单中的文件名相对 `skills/atomic/refactored_sdk/`；仅写文件名的 `*_mixin.py` 相对 `adapters/hardware/leju_wheeled/mixins/`；节点文件位于 `orchestration/nodes/`。其余带目录的项目路径均相对 LeTools 仓库根目录，命令从仓库根目录执行。人工分层测试入口位于 `apps/test_internal/{adapters,skills,nodes}/`，不要与框架实现目录混淆。

## 架构约定

```
Skill (本层)         →  Node (orchestration/nodes/)  →  JSON 行为树
    │
    └── hardware.xxx()     ← IHardware 接口
         └── _xxx_manager  ← Adapter 内部 SDK 管理服务
              └── robot_sdk.control.xxx()  ← Kuavo 底层 SDK
```

所有需硬件依赖的技能通过 `get_shared_hardware()` 获取 `IHardware` 单例注入；纯编排工具技能无硬件依赖。

---

## 技能清单

### 1. 手臂控制

#### 六种新控制技能的完成语义

`set_arm_joint/pose`、`set_arm_joint_traj/pose_traj`、`timed_arm_joint/pose` 及对应 Node 只执行一次发送调用并缓存结果，不包含反馈到位检查。`is_finished()` 表示已有调用结果，节点 SUCCESS 不保证机械臂到位；不会自动调用 `get_arm_joint()` / `get_arm_pose()` 轮询反馈。

Timed 技能透传服务结果，不根据 `actual_time` 等待机械运动完成；同步 SDK 轨迹仍阻塞当前 tick，发送调用返回后即完成技能，不追加末帧验收。`timeout` 仍为技能生命周期超时，不是运动时长或到位等待时长。既有模式准备、focus 设置及 Adapter 反馈查询接口保持不变，详见下文各接口说明。

| 技能文件 | 功能 | 调用的 Adapter 方法 | 底层链路 |
|---------|------|-------------------|---------|
| `arm_joint_traj_sdk.py` | 手臂 14 关节轨迹（多关键点，自动 MPC） | `hardware.send_arm_joint_traj_sdk()` | `sdk_control_mixin.py` → `ArmSDKManager.move_joint_traj_auto()` → `robot_sdk.control.control_arm_joint_positions()` |
| `set_arm_joint.py` | 双臂关节单目标发送（固定deg） | `hardware.set_arm_joint(joint)` | `ArmMixin` → 已有 `LowLevelSDKManager.control_arm_joint_positions()` → 原生SDK |
| `set_arm_joint_traj.py` | ArmAPI按总时间重采样双臂关节轨迹（deg） | `hardware.set_arm_joint_traj(joint_traj, total_time)` | `ArmMixin` → LowLevelSDKManager → ArmAPI.move_joint_traj |
| `set_arm_pose_traj.py` | ArmAPI轮式双臂末端轨迹（m/deg） | `hardware.set_arm_pose_traj(left_traj, right_traj, total_time, ...)` | `ArmMixin` → LowLevelSDKManager → ArmAPI.move_eef_traj_wheel_mpc |
| `get_arm_joint.py` | 双臂14维关节反馈（固定deg） | `hardware.get_arm_joint()` | `ArmMixin` → `LowLevelSDKManager.get_arm_joint()` → SDK state |
| `set_arm_control_mode.py` | 设置手臂模式（整数0/1/2） | `hardware.set_arm_control_mode(control_mode)` | `ArmMixin` → `ArmRosManager` → ROS 设置服务 |
| `get_arm_control_mode.py` | 查询手臂模式及名称 | `hardware.get_arm_control_mode()` | `ArmMixin` → `ArmRosManager` → ROS 查询服务 |
| `set_arm_pose.py` | 双臂末端单目标（xyz米、ZYX欧拉deg） | `hardware.set_arm_pose(left_pose, right_pose, frame='local')` | `ArmMixin` → 已有末端SDKManager调用 → SDK control |
| `get_arm_pose.py` | 双臂末端反馈（m/deg，TF/FK可选） | `hardware.get_arm_pose(frame='local', source='tf', fk_frame=None)` | `ArmMixin` → `LowLevelSDKManager.get_arm_pose()` → SDK tools/FK |
| `get_arm_ik_result.py` | 双臂目标位姿求14维关节解（deg，不发送运动） | `hardware.get_arm_ik_result(left_pose, right_pose, frame='local', ik_frame=..., joint=None)` | `ArmMixin` → `LowLevelSDKManager.get_arm_ik_result()` → SDK arm_ik |
| `get_arm_fk_result.py` | 给定14维关节计算双臂位姿（m/deg，不读反馈） | `hardware.get_arm_fk_result(joint, frame='local', fk_frame=...)` | `ArmMixin` → `LowLevelSDKManager.get_arm_fk_result()` → SDK arm_fk |
| `reset_arm.py` | 请求手臂模式 1，等待后请求模式 2 | `hardware.set_arm_control_mode(control_mode)` | ROS 1 arm 服务 |
| `arm_reset_sdk.py` | 双臂归位到初始姿态 | `hardware.arm_reset()` | `sdk_control_mixin.py` → `ArmSDKManager.arm_reset()` → `robot_sdk.control.arm_reset()` |

**参数说明**：
- 末端轨迹点格式：`[x, y, z, qx, qy, qz, qw]`（位置 + 四元数）
- 关节角度格式：14 个 float，顺序 `[左臂J0-J6, 右臂J0-J6]`（用户角度单位），镜像规则 J0/J3/J6 保持原值，J1/J2/J4/J5 取反

### 新双臂关节接口

- `SetArmJointParams(joint=...)`：必填14维角度（deg），左臂7个、右臂7个；无默认运动目标。复用现有单目标SDKManager实现，但不复用旧入口的 `angle_unit` 语义。
- 单目标技能正常返回后保存 `Result`，重复 execute 不重复发送。成功表示单次SDK调用成功，`data=None`，不等待到位。`timeout` 是技能执行超时，不是运动时长。
- 单目标节点为 `SetArmJoint`，读取joint参数，支持列表、JSON字符串及READ_BOARD运行时绑定；dry-run校验参数但不访问硬件。
- 独立的 `arm_mixin.py`（`ArmMixin`）通过 `convert_angle` 转换deg到rad，Manager使用rad直调原生SDK。注册到现有Hardware，不更改生命周期或旧SDKControlMixin接口。
- 原生SDK单目标会裁剪超限角度。SDK内部可能切到ExternalControl，新封装不额外设置/恢复MPC、不插值、不提供到位保证；相应物理限位由SDK处理。
- 旧 `send_arm_joint_positions_sdk`、`send_arm_joint_traj_sdk`、旧技能和场景均保留原行为，特别是旧轨迹仍走自动MPC/重采样路径，不能当作新接口的同义方法。
- Mock验证见 `tests/test_set_arm_joint.py` 和 `adapters/hardware/leju_wheeled/services/sdk_manager/tests/test_low_level_sdk_manager.py`，不下发真机指令。

### 双臂关节与末端反馈

- `get_arm_joint()`：无业务输入，返回 `Result.data` 为14维反馈角（固定deg）。直接读low Manager的SDK state，旧 `get_arm_joint_positions()` 仍返回rad且依赖arm Manager，不修改其调用和单位。
- `set_arm_pose(left_pose, right_pose, frame='local')`：左右必须同时提供 `[x,y,z,yaw,pitch,roll]`，位置m、欧拉角deg，不接受单臂缺省或默认位姿补齐。Mixin转rad及xyzw四元数再调用已有Manager末端控制；成功只表示发送完成。
- `get_arm_pose(frame='local', source='tf', fk_frame=None)`：返回 `left_pose/right_pose` 两个6维m/deg列表以及 `frame/source`。local映射base_link，world映射odom（不是map）；默认TF读 `zarm_l7_end_effector/zarm_r7_end_effector`。source只接受tf/fk，失败不静默换来源。
- FK读取当前SDK关节反馈（rad）后调用原生 `arm_fk`；必须提供确认后的 `fk_frame`，它应与FK模型输出参考系一致。若和请求系不同，通过SDK TF变换后返回；缺少FK服务或TF返回失败。FK可配置自定义工具偏移，TF与FK对应的末端点可能不同，使用前须确认，不能仅凭名称当成相同实测。
- 不将deg塞进Core的 `Pose6D`；其内部仍使用rad。公开末端接口使用普通6维列表，四元数只在Adapter/Manager边界使用。
- 对应技能/节点为 `GetArmJoint`、`SetArmPose`、`GetArmPose`。单次执行后缓存结果；getter Node按 `output_key` 写黑板（默认arm_joint/arm_pose），初始化清空输出，失败不留下旧值；dry-run成功不伪造反馈，输出为None。
- 反馈均不保证首帧或新鲜度；SDK FK需要可用 `/ik/fk_srv`（上游说明涉及WithIK初始化），当前不改全局SDK初始化。新接口不增加自动到位等待、模式恢复、单臂控制或生命周期。
- 离线验证见 `tests/test_arm_feedback_pose.py` 和low Manager测试。Mock通过不证明实际运动或物理解算精度。

### 双臂IK/FK纯计算

- `get_arm_ik_result(left_pose, right_pose, frame='local', ik_frame=None, joint=None)`：左右目标为6维`[x,y,z,yaw,pitch,roll]`（m/deg），必填`ik_frame`为模型基准对应的整机TF frame；可选14维`joint`作为q0（deg），返回`Result.data`为14维关节解（deg）。不发送运动、不自动切模式；未知基准或TF缺失直接失败。
- `get_arm_fk_result(joint, frame='local', fk_frame=None)`：给定14维deg关节计算双臂位姿（m/deg），不读实时关节。输出结构与get_arm_pose相同，包含left_pose/right_pose/frame/source='fk'/fk_frame。现有get_arm_pose(source='fk')只读一次反馈后复用该计算函数。
- 当前v62上半身模型的内部base_link实际对应整机waist_yaw_link，不能仅看同名base_link就认为坐标相同。模型基准及eef_z_offset工具偏移必须人工确认；local=整机base_link，world=odom。跨系计算使用当前TF，不保证模型结果与实测独立或同步。
- 新IK通过low Manager调用SDK原生arm_ik，显式传KuavoIKParams（当前SDK下层不能处理params=None）；SDK默认求解参数不等于旧solve_ik的精度、constraint_mode、主备回退、跳变检查和历史yaw补偿。**旧solve_ik/IkSolveRequest/IkSolution保持不动**，码垛调用及rad/四元数契约不改，不能无感替换成新IK。旧SDK直调业务也暂不自动改写。
- 对应Skill/Node为GetArmIkResult、GetArmFkResult；结果单次缓存，Node写output_key（默认arm_ik_result/arm_fk_result），dry-run仅校验、输出None。原生IK/FK依赖IK服务和模型配置；本次不更改SDK初始化或上游模型。
- 六个独立计算示例在apps/test_internal的adapters/skills/nodes下；顶部填写参数，纯计算结果不会自动发送，输入空时不初始化硬件。测试见tests/test_arm_kinematics.py和low Manager测试。

### 控制器端MultiCmd关节目标

- `timed_arm_joint(left_arm_joint=None, right_arm_joint=None, desire_time=None, is_sync=True)`：左右各7维deg，至少提供一侧；None表示不提交，空列表/错误维度/非有限值失败。desire_time必须为大于0的有限秒数。固定deg，不受旧angle_unit影响。
- 调用链为Node → Skill → IHardware → 新 `TimedCmdMixin`（timedcmd_mixin.py）→ 已有TimedRosManager.send_multi_commands → `/mobile_manipulator_timed_multi_cmd`。左臂只发planner8，右臂只发planner9，双臂在同一请求中发8+9，角度在新Mixin中只转换一次到rad。
- `is_sync=True`统一本次规划器时长，**不是Python等待机械完成**。Result.data透传服务的actual_time；不是到位实测，也不是硬速度上限。服务返回失败不伪装成功。
- 未提交的另一臂不补零、不读反馈来合成保持指令，不停止或覆盖其已有轨迹；并发/之前未结束的运动仍可继续。运动Adapter不切模式；Skill/Node默认 `prepare_arm_control=True`，先请求 `set_arm_control_mode(2)` 成功后提交目标，False时跳过。失败/异常缓存且不发令，不经模式1、不自动恢复或重试。切2可能激活残留目标，调用前须确认控制器状态，不能当作清空、停止或实时模式确认。
- 与 `set_arm_joint_traj`（原生ArmAPI客户端100Hz重采样）分开；ROS1 旧双臂 send_arm_joint_timed 已退役，send_timed_multi_commands 保留；ROS2 同名兼容接口保留。需ROS timed Manager；模式准备用 ROS arm。
- Skill/Node为TimedArmJoint；节点还支持互斥的14D `joint_angles` 输入（运行时拆分），以及 `actual_time_output_key` 输出时长（字段缺失（含无返回数据）回退本次desire_time），供独立WaitSeconds读取。发送技能不等待。其他参数同名，节点支持JSON及运行时黑板输入，dry-run仅校验不访问硬件。示例在apps/test_internal三层目录，现场参数以脚本为准；Adapter仅需ROS timed，Skill/Node默认模式准备另需 ROS arm Manager。不提供focus参数。离线测试见tests/test_timed_arm_joint.py。

### 控制器端MultiCmd末端目标

- `timed_arm_pose(left_pose=None, right_pose=None, desire_time=None, frame='local', is_sync=True)`：至少提供一侧6维 `[x,y,z,yaw,pitch,roll]`，固定m/deg；时长必填大于0。None表示不提交该臂，不补默认位姿、不停止其既有运动。
- `frame` 接受局部系 `local`、`base`、`base_link`（左 `6`、右 `7`）或世界系 `world`、`odom`（左 `4`、右 `5`）。双臂共用所选参考系，目标需按该系填写。位置保持 m，姿态角由 deg 转为 rad。
- 复用TimedRosManager的multi服务，双臂仅一次请求；is_sync仅表示规划时长同步，返回actual_time但不等待到位。运动Adapter不切模式、不改控制流、不自动归位或停止。
- Skill/Node默认 `prepare_arm_control=True`，先调用 `set_arm_control_mode(2)`，返回成功后才设置focus并提交目标；设False可跳过，由调用方负责准备。模式准备失败/异常会缓存失败，不设置focus、不提交目标，不经模式1、不自动切回或重试。Skill/Node示例启用ROS timed 和 arm Manager，Adapter仍只需ROS timed。切2可能激活控制器已有目标，调用前必须人工确认无危险残留；此选项不是清空/停止机制，也不保证实测到位。
- `TimedArmPoseParams` 中的 `focus_ee`、`focus_z` 分别接受bool或None，默认None不修改已有焦点；显式值由Skill按ee→z调用独立Adapter话题封装，再调用纯运动 `timed_arm_pose`，不作为MultiCmd请求参数。ee=True末端优先（躯干可能参与）、False躯干优先；z为Z焦点跟随开关。设置失败不发令，失败Result原样透传；已生效的设置不回滚、结束不恢复，两次发布与服务请求非原子，也不保证控制器已应用。focus是全局持久状态，单臂请求也可能影响全身，False/False不保证躯干绝对不动。不新增独立focus Skill/Node。
- 对应 `TimedArmPoseSkill` / `TimedArmPose`，支持运行时黑板输入与dry-run校验。旧末端Timed接口保留，不改写旧场景。三层人工示例为 `apps/test_internal/{adapters,skills,nodes}/timed_arm_pose.py`，Adapter示例只发目标，Skill/Node示例支持focus；现场已填写的目标与时长以文件为准；测试见 `tests/test_timed_arm_pose.py`。

### SDK ArmAPI定时执行

- `set_arm_joint_traj(joint_traj, total_time)`：至少两帧14维角度（固定deg），Mixin转rad，LowLevelSDKManager复用RobotSDK惰性创建原生ArmAPI，调用 `move_joint_traj(asynchronous=False, mpc_ctrl_mode=ArmOnly)`。SDK按总时间100Hz重采样关键点，不接收每帧时间；第一帧应由调用方明确提供，不自动读取反馈或插入当前状态。
- `set_arm_pose_traj(left_traj, right_traj, total_time, frame='local', direct_to_wbc=True, back_default=False)`：双臂必须等长、至少两帧6维`[x,y,z,yaw,pitch,roll]`（m/deg），转换为米/xyzw四元数后调用原生 `move_eef_traj_wheel_mpc(asynchronous=False, mpc_ctrl_mode=ArmOnly)`。默认local，支持world/odom。这里只支持轨迹，不将单个目标自动补成两帧。
- `total_time` 必填有限且至少0.01秒，避免SDK不足一个100Hz周期仅下发首点。`direct_to_wbc=True`要求SDK切DirectToWbc；False并不主动切回ThroughFullBodyMpc。`back_default=True`结束时请求NoControl/ThroughFullBodyMpc，不是恢复调用前状态，也不切回手臂模式0/1；默认False，异常时不承诺恢复。
- 两者均由SDK准备ExternalControl/ArmOnly，直接使用原生ArmAPI；不替换旧ArmSDKManager自研重采样和TimedCmd服务。新轨迹不接收每帧times，不调用 `/mobile_manipulator_timed_single_cmd`。旧的本仓原生带时间点轨迹封装已经删除，不保留兼容别名。
- 同步调用阻塞Adapter/Skill及Node当前tick，节点不适合要求可取消的Parallel。SDK的同步返回值是None，不按bool判断；Result.success仅表示ArmAPI调用未抛异常，不保证模式切换或每帧发送的返回值成功。SDK内部不汇总这些bool，也不保证实测到位，因此不提供arrived或actual_time。SDK重采样实际耗时可能长于total_time。
- 末端四元数沿用SDK的分量线性插值，不改为SLERP；封装仅对关键点归一化并对齐相邻等价符号，避免q/-q插出零值，不是完整笛卡尔路径或姿态速度规划。
- 对应Skill/Node为SetArmJointTraj、SetArmPoseTraj，单次执行缓存结果；dry-run仅校验不访问硬件。SkillBase超时只在调用前检查，不能中途取消同步SDK循环。SDK ArmAPI执行池由Manager关闭时释放，不自动复位机器人；同一Manager不要并发执行轨迹或shutdown。
- 三层人工脚本在 `apps/test_internal/{adapters,skills,nodes}/set_arm_joint_traj.py` 和 `set_arm_pose_traj.py`，顶部参数留空，时长None，无命令行参数。验证见 `tests/test_timed_arm_api.py` 及low Manager测试，仅Mock，不下发指令。

### 轮式 ROS 1 手臂控制模式与复位

手臂模式经 `ArmMixin → ArmRosManager` 访问控制器。可用 `ros_managers_whitelist=["arm"]` 单独启用此组，SDK 白名单可为空。

| 接口 | ROS 服务 | 返回 |
|---|---|---|
| `get_arm_control_mode()` | `/humanoid_get_arm_ctrl_mode` | `Result.data={"mode": int, "name": str}` |
| `set_arm_control_mode(control_mode)` | `/wheel_arm_change_arm_ctrl_mode` | 服务接受时 `Result.success=True`，`data=None` |

两项服务均使用 `kuavo_msgs/changeArmCtrlMode`，模式为整数 0（ArmFixed）、1（AutoSwing）、2（ExternalControl）。每次调用发送一次请求，服务发现限时 5 秒。服务异常、拒绝或查询值非法均直接返回失败。此路径直接访问控制器，跳过 SDK 缓存、重试和碰撞检查流程。SDK 的碰撞检查参数默认关闭。模式 1 可能触发运动，服务接受只表示请求提交成功。

`GetArmControlMode` 将查询字典写入 `output_key`，默认 `arm_control_mode`。节点初始化时清空输出键，dry-run 时保持空值。`SetArmControlMode` 的 `control_mode` 必填，可从黑板读取。两个技能按初始化周期缓存结果。

`ResetArmSkill` 接收 `ResetArmParams(reset_wait_sec=...)`，等待时长由操作者提供，必须是正有限秒数。技能顺序请求模式 1、同步等待、请求模式 2，缓存该次初始化的结果。模式 1 失败时结束，模式 2 失败时返回该服务的失败结果。成功表示两次请求被接受，等待时长由调用方结合实测选择。`arm_reset_sdk` 是调用 SDK 归位能力的独立技能。

人工入口见 [双臂接口分层测试](../../../apps/test_internal/_arm_test.md)。复位示例为 Skill 层的 `apps/test_internal/skills/reset_arm.py`。

### 2. 底盘控制

| 技能文件 | 功能 | 调用的 Adapter 方法 | 底层链路 |
|---------|------|-------------------|---------|
| `base_pose_local.py` | 底盘本体坐标系相对位姿移动 | `hardware.send_base_pose(x, y, yaw, frame=LOCAL)` | `base_control_mixin.py` → 适配器内部等待到达时间反馈 |

### 3. 头部与下肢

| 技能文件 | 功能 | 调用的 Adapter 方法 | 底层链路 |
|---------|------|-------------------|---------|
| `head_control_sdk.py` | 头部偏航/俯仰控制（旧入口保留） | `hardware.control_head_sdk(yaw, pitch)` | `sdk_control_mixin.py` → `LowLevelSDKManager.control_head()` → `robot_sdk.control.control_head()` |
| `set_head_pose.py` | 单次发送头部目标角（度） | `hardware.set_head_pose(yaw, pitch)` | `head_mixin.py` → `LowLevelSDKManager.set_head_pose()` → SDK control |
| `get_head_pose.py` | 单次读取头部反馈角（度） | `hardware.get_head_pose()` | `head_mixin.py` → `LowLevelSDKManager.get_head_pose()` → SDK state |
| `leg_joint_sdk.py` | 下肢 4 关节控制 | `hardware.send_leg_joint_sdk()` | `sdk_control_mixin.py` → `LowLevelSDKManager.move_wheel_lower_joint_auto()` → `robot_sdk.control.control_leg_joint_positions()` |

### 头部姿态输入输出

- `SetHeadPoseParams(yaw=..., pitch=...)`：两个角度均必填，单位固定为度，参数名不带单位后缀；不受 Adapter 的 `angle_unit` 影响。技能仅发送一次，不等待到位，成功返回 `Result` 且 `data=None`，失败透传错误信息。
- `GetHeadPoseParams()`：无业务输入；成功返回 `Result.data={"yaw": float, "pitch": float}`，单位固定为度。读取 SDK 的传感器反馈缓存，不是上一次目标角。每次技能初始化后读取一次；再次获取需重新初始化技能。
- 调用链为 Node → Skill → IHardware → HeadMixin → LowLevelSDKManager → SDK。Mixin 使用 math_utils.convert_angle 转换度/弧度，Manager 同名方法直接调用 SDK，不复用旧 control_head。原 Hardware 生命周期和 BaseSDKManager 初始化流程保持不变。
- SDK 缓存没有首帧标记或时间戳，初始化默认零值可能被读出，也无法识别断流后的旧数据。本次仅验证返回值为两维有限角度，不提供反馈有效性/新鲜度保证，不可仅凭一次读取证明到位。
- 行为树节点为 `SetHeadPose` / `GetHeadPose`；getter 的 `output_key` 默认 `head_pose`，将结果字典写入黑板。读取开始清空该键，失败不留下上一次结果；dry-run 不访问硬件、不伪造反馈，输出保持 `None`。
- 旧接口、旧技能节点和场景保留；IHardware 新方法默认返回不支持，不增加抽象方法要求。
- 离线测试见 tests/test_head_pose.py、tests/test_head_pose_app_scripts.py 和 LowLevelSDKManager 的测试，不发送真机指令。

### 躯干单帧输入（新增，不替换旧路径）

| Skill / Node | 必填输入 | SDK 链路 |
|---|---|---|
| `SetTorsoJointSkill` / `SetTorsoJoint` | `joint=[knee,leg,waist_pitch,waist_yaw]`，4维deg | `TorsoMixin` → `LowLevelSDKManager.control_wheel_lower_joint` → SDK同名方法 |
| `SetTorsoPoseSkill` / `SetTorsoPose` | `pose=[x,z,yaw,pitch]`，4维m/deg | `TorsoMixin` → `LowLevelSDKManager.control_torso_6dof` → SDK `control_torso_pose` |

- 参数默认空，不提供默认物理目标；拒绝维度错误、bool、NaN/inf。公共单位不受 `angle_unit` 影响。
- 关节保持deg下发；位姿映射SDK `(x,0,z,0,pitch_rad,yaw_rad)`，固定y/roll为0并将角度转rad。参考语义沿用控制器当前配置，不提供frame切换或TF变换。
- 使用已初始化的 `low` Manager。只调用一次并缓存Result（包括失败/异常）；成功data=None，仅表示SDK报告发送成功。Skill不自动切模式/focus、不插值、不sleep、不查询反馈、不保证单帧能完成运动。取消不撤销已发送目标。
- Node支持JSON数组与运行时READ_BOARD；dry-run只校验，不获取硬件。已有SDK/Timed/ROS接口、Skill和场景均保留，不能将带插值的旧动作直接换成单帧节点。
- 离线回归：`tests/test_set_torso.py`，全部使用Mock，不下发真机指令。
- 三层人工入口：`apps/test_internal/{adapters,skills,nodes}/set_torso_joint.py` 和 `set_torso_pose.py`，目标默认空，先校验后初始化硬件，仅启用low Manager；说明见 `apps/test_internal/_torso_test.md`。

### 4. 通用 TimedCmd

| 技能文件 | 功能 | 调用的 Adapter 方法 | 底层链路 |
|---------|------|-------------------|---------|
| `timed_multi_command.py` | 躯干与手臂组合控制 | `hardware.timed_multi_command()` | 固定 m/deg，一次请求返回规划时长 |

### 5. 编排工具（无硬件依赖）

| 技能文件 | 功能 | 实现方式 |
|---------|------|---------|
| `wait_for_enter.py` | 等待用户按 Enter 后继续 | `input()` 阻塞，DRY_RUN 环境自动跳过 |
| `wait_seconds.py` | 阻塞等待指定秒数 | `time.sleep()`，DRY_RUN 环境自动跳过 |

---

## 对应测试脚本

上肢测试入口见[双臂接口分层测试](../../../apps/test_internal/_arm_test.md)与[头部接口分层测试](../../../apps/test_internal/_head_test.md)。两份说明中的命令均从仓库根目录执行，目标参数由操作人员填写；不要批量运行或将 Mock 通过视为真机验收。

| 技能 | 测试脚本 |
|------|---------|
| `arm_joint_traj_sdk` | `apps/test_kuavo_5w_refactored/sdk/02_arm/test_arm_joint_traj.py` |
| `arm_reset_sdk` | `apps/test_kuavo_5w_refactored/sdk/02_arm/test_arm_reset.py` |
| `base_pose_local` | `apps/test_kuavo_5w_refactored/sdk/01_base_control/test_cmd_pose_base.py` |
| `head_control_sdk` | `apps/test_kuavo_5w_refactored/sdk/06_services/test_head_control.py` |
| `leg_joint_sdk` | `apps/test_kuavo_5w_refactored/sdk/02_lower_body/test_leg_joint.py` |

---

## 关键源码位置

| 层级 | 路径 |
|------|------|
| 旧 SDK 控制入口 | `adapters/hardware/leju_wheeled/mixins/sdk_control_mixin.py` |
| 新双臂接口 | `adapters/hardware/leju_wheeled/mixins/arm_mixin.py` |
| 新头部接口 | `adapters/hardware/leju_wheeled/mixins/head_mixin.py` |
| 底盘适配器 | `adapters/hardware/leju_wheeled/mixins/base_control_mixin.py` |
| Arm SDK 管理器 | `adapters/hardware/leju_wheeled/services/sdk_manager/arm_sdk_manager.py` |
| LowLevel SDK 管理器 | `adapters/hardware/leju_wheeled/services/sdk_manager/low_level_sdk_manager.py` |
| 硬件工厂 | `adapters/hardware/factory.py` |
| 共享硬件单例 | `orchestration/shared_hardware.py` |
| 编排节点（薄封装） | `orchestration/nodes/` |
| 行为树场景 | `orchestration/scenarios/scenarios_internal/refactored_sdk_atomic_v1/` |

## 躯干 Timed 控制补充

| IHardware方法 | Skill / Node | 必填目标 | planner |
|---|---|---|---|
| `timed_torso_joint(joint, desire_time, is_sync=True)` | `TimedTorsoJointSkill` / `TimedTorsoJoint` | `[knee,leg,waist_pitch,waist_yaw]`，4维deg | 3 |
| `timed_torso_pose(pose, desire_time, is_sync=True)` | `TimedTorsoPoseSkill` / `TimedTorsoPose` | `[x,z,yaw,pitch]`，4维m/deg | 2 |

- 均由 `TimedCmdMixin` → `TimedRosManager.send_multi_commands()` 发一次MultiCmd请求（即便只有一个planner），不经旧的全局angle_unit换算路径。关节4维全部转rad，位姿只转换yaw/pitch；pose不暴露y/roll、不做TF变换。
- `desire_time` 必填大于0有限秒数，`is_sync` 必须为bool，仅表示规划时长同步；目标默认空。Adapter不切模式/focus，不等待，不使用LowLevelSDKManager发送运动目标。
- `prepare_arm_control=True` 时，Skill 在提交前通过 ROS arm Manager 请求手臂模式 2。切换前需确认控制器的残留目标。`TimedTorsoPoseParams` 还可分别设置 `focus_ee`、`focus_z`，默认值 `None` 沿用当前设置。显式配置时，在模式准备后依次设置焦点，全部成功后提交目标。
- Skill缓存完整Result及异常失败，不重复发令、不sleep、不检查到位；服务返回 `actual_time` 是规划时长，不是实际反馈或停止证明。
- Node支持运行期READ_BOARD与dry-run参数校验，可选 `actual_time_output_key` 将规划时长写黑板供独立WaitSeconds使用。初始化清空旧输出，只有缺字段时回退desire_time，显式null/bool/负数/非有限值失败；节点自身不等待。dry-run不获取硬件，输出请求时长仅供编排干跑，不伪造实测反馈。
- 人工脚本按Adapter/Skill/Node三层放在 `apps/test_internal/` 对应子目录，公共配置与结果校验统一为 `_timed_test.py`，说明见 `apps/test_internal/_timed_test.md`；两个手臂Timed入口也使用该公共模块。旧SDK/Timed接口和场景不删除、不迁移。

## 躯干与手臂 Timed 组合目标

`TimedMultiCommandSkill` 接收 `TimedMultiCommandParams(commands=..., desire_time=..., is_sync=True, prepare_arm_control=True)`。每项命令使用 `planner_index`、`cmd_vec` 和可选 `desire_time`。省略单项时长时使用批次 `desire_time`，解析后的每项时长都必须为正有限秒数。

| 部位 | planner_index | 目标格式 |
|---|---|---|
| 躯干 | `2` | 位姿 `[x, z, yaw, pitch]` |
| 躯干 | `3` | 关节角 `[knee, leg, waist_pitch, waist_yaw]` |
| 左臂 / 右臂 | `4` / `5` | 世界系（`odom`）末端位姿 `[x, y, z, yaw, pitch, roll]` |
| 左臂 / 右臂 | `6` / `7` | 局部系（`base_link`）末端位姿 `[x, y, z, yaw, pitch, roll]` |
| 左臂 / 右臂 | `8` / `9` | 单臂 7 个关节角 |

每批包含恰好一个躯干目标和至少一侧手臂目标，每侧手臂最多选一个 planner。双臂末端位姿使用同一个参考系。一侧使用关节角时，另一侧可以选任意参考系的位姿。仅控制躯干或手臂时使用对应的单部位 Timed 技能。

位置用 m，角度用 deg。轮式 ROS 1 Adapter 转换角度后通过 ROS timed Manager 提交一次 MultiCmd。Skill 默认在提交前通过 ROS arm 请求手臂模式 2，模式准备失败时停止提交。Skill 在一次初始化中缓存提交结果，服务返回后即结束。`is_sync` 只同步规划时长。

`focus_ee` 和 `focus_z` 可分别传入布尔值，默认 `None` 时沿用控制器当前设置。显式配置的焦点在模式准备后依次设置，失败时停止提交。轮式 ROS 2 实现复用原有多体规划接口。

`TimedMultiCommand` 支持运行期黑板参数和 dry-run 校验。可选 `actual_time_output_key` 在初始化时清空，成功时写服务规划时长。字段缺失或 dry-run 时写本批次最长请求时长。三层人工测试入口与填写规则见 `apps/test_internal/_timed_test.md`。

## 躯干反馈与SDK关节轨迹

- `get_torso_joint()`：经 `TorsoMixin → LowLevelSDKManager` 读取SDK `joint_state.position[:4]`（rad），Adapter转换为固定deg的 `[knee,leg,waist_pitch,waist_yaw]`。不受angle_unit影响。缺失、短数组或非法值失败，不补零；缓存不保证首帧/新鲜度，不用于证明到位。
- `set_torso_joint_traj(joint_traj, total_time)`：每帧4维deg，必须是嵌套列表，至少一个关键帧；total_time必填有限数且至少0.01秒（SDK 100Hz采样间隔，非物理限值）。没有默认目标或时长。
- 链路为 `TorsoMixin → LowLevelSDKManager → TorsoAPI.move_wheel_lower_joint(asynchronous=False)`。Manager先校验参数/反馈，再调用SDK。SDK会再次读取状态、自动插入当前起点、请求MPC ArmOnly、均匀分配关键帧并100Hz重采样发送。不额外切手臂模式或focus，也不自动恢复MPC。前置反馈检查不提供原子快照或新鲜度保证。
- SDK同步返回None，Result.success仅表示调用未抛异常，data=None。SDK内部不汇总模式切换和逐帧发送的bool，因此不能保证逐帧接收或实测到位。不提供actual_time；阻塞当前tick，Skill超时/cancel无法中断同步SDK循环，不适合要求可取消的Parallel。
- Skill缓存完整成功或失败结果，重新初始化后才再次读取/执行。`GetTorsoJoint` 的output_key默认torso_joint，初始化先清空旧输出，失败或dry-run保持None。`SetTorsoJointTraj` 支持运行期黑板轨迹/时长与dry-run校验；干跑不访问硬件。
- TorsoAPI使用原有low Manager的RobotSDK，惰性创建；shutdown释放其线程池，不与同步执行并行调用。新接口为IHardware可选方法，旧控制链和场景均保留。
- 人工入口在 `apps/test_internal/{adapters,skills,nodes}/get_torso_joint.py` 与 `set_torso_joint_traj.py`；只启用low Manager，具体见 `apps/test_internal/_torso_test.md`。自动化回归均使用Mock，不执行真机入口。

## MultiCmd ROS管理器迁移

`timed_arm_joint/pose`、`timed_torso_joint/pose`、`timed_multi_command` 及 `send_timed_multi_commands` 均由 `TimedRosManager` 直接调用 `/mobile_manipulator_timed_multi_cmd`。管理器位于 `services/ros_manager/timed_ros_manager.py`，由 Hardware 初始化 ROS 节点后检查 ROS 就绪状态。发送时查找服务，服务发现超时为 5 秒。每次调用提交一次目标。

配置分离：`ros_managers_whitelist=["timed"]` 开启Timed ROS后端（默认同时启用 timed、torso、mpc、arm），`skip_ros_managers=True` 或空ROS白名单关闭。`skip_sdk_managers` 仅跳过SDK，不再代表禁用ROS Manager。纯Timed Adapter使用 `sdk_managers_whitelist=[]`；带模式准备的 Skill/Node 使用 `ros_managers_whitelist=["timed", "arm"]`，SDK 白名单为空。ROS与SDK白名单中的timed不是同一个管理器。

`TimedCmdManager` 提供 SDK SingleCmd、Ruckig、离线轨迹和 IK 可达性接口，其 `send_multi_commands` 转发到 `TimedRosManager`。默认硬件配置会同时初始化 SDK 能力和 ROS 后端。`send_timed_multi_commands` 按 `angle_unit` 转换，`timed_arm_joint/pose`、`timed_torso_joint/pose` 和 `timed_multi_command` 使用固定 m/deg。控制器继续执行已经接受的目标，直至控制端另行处理。

## 躯干当前姿态、初始姿态与复位

| 接口 | 后端 | 成功data |
|---|---|---|
| `get_torso_pose()` | TorsoMixin → LowLevelSDKManager → SDK TF查询 | `{pose:[x,z,yaw,pitch],frame:'base_link',link:'waist_yaw_link',source:'tf'}` |
| `get_torso_pose_initial()` | TorsoMixin → TorsoRosManager → 初始姿态服务 | `{pose:[x,z,yaw,pitch],frame:None,source:'initial_service'}` |
| `reset_torso()` | TorsoMixin → TorsoRosManager → 复位服务 | `{accepted:True,estimated_time:float或None}` |

两种pose公开单位m/deg。当前位姿只查waist_yaw_link相对base_link，不用目标或初始姿态作fallback，不保证TF缓存新鲜度；忽略反馈y/roll只返回四分量，并非将原始TF强制置零。初始服务响应无frame字段，保留来源信息，不伪称做过base_link变换或读取当前实测；服务angular按ROS角度rad转换为公共deg。

复位通过 `/mobile_manipulator_reset_torso` 的SetBool(True)提交，初始查询通过 `/mobile_manipulator_get_torso_initial_pose` 的getLbTorsoInitialPose(isNeed=True)。TorsoRosManager不依赖SDK、不自行init_node，服务发现5秒不代表整调用硬超时，无自动重试。复位成功只代表接受；服务message可解析为非负有限时间时填estimated_time，否则None，不将已接受误报为失败。

两个查询Node的output_key默认torso_pose/torso_pose_initial，初始化清空、失败/dry-run保持None；Skill单次缓存Result，重复tick不重复查询/复位。ResetTorso不切额外模式，不等待或检查到位。旧命名get_torso_initial_pose/reset_torso_to_initial及旧技能均保留。

配置：get_torso_pose需SDK low；初始查询/复位仅需 `ros_managers_whitelist=["torso"]` 且SDK白名单可为空。ROS 管理器默认启用 timed、torso、mpc、arm，空白名单/skip_ros_managers可禁用。三层人工脚本在apps/test_internal对应目录，reset_torso.py默认CONFIRM_RESET=False，在初始化硬件前拦截，必须人工确认现场安全；关闭硬件不等于撤销已接受的复位。

## 躯干Ruckig持久规划限制

`timed_torso_ruckig_params(mode, velocity_max, acceleration_max, jerk_max, velocity_min=None, acceleration_min=None, is_sync=True)` 经 `TorsoMixin → TimedRosManager` 调用 `/mobile_manipulator_set_ruckig_planner_params`，不初始化SDK。

- mode必填：pose对应planner2，四维[x,z,yaw,pitch]；joint对应planner3，四维[knee,leg,waist_pitch,waist_yaw]。不接受其他planner，不按Timed手臂编号套用。
- 三个max均必填4维正有限数，两个min若显式填写必须为4维负有限数；省略时明确取对应-max，允许不对称幅值。拒绝bool、NaN/inf、零、错维度，不提供默认物理限制。
- 公开速度/加速度/jerk单位依次为m/s、m/s²、m/s³或deg/s、deg/s²、deg/s³；pose前两维为线量、后两维角量，joint全为角量。Adapter将所有角量导数统一转rad制，包括下界，不受angle_unit影响。
- is_sync为规划同步配置，不是Python等待运动完成。服务成功消息透传，data=None；失败/异常返回失败，不自动重试。服务发现5秒不代表整个调用硬超时。
- 参数会持续影响后续规划，不仅当前动作；这是规划限制，不是硬件安全限值。不发送目标、不切模式/focus、不自动恢复。Skill每次初始化仅设置一次并缓存成功或失败；Node支持运行期黑板和dry-run校验，不增加输出键。
- 三层人工入口：`apps/test_internal/{adapters,skills,nodes}/timed_torso_ruckig_params.py`。MODE默认空，三个max默认空，先校验再初始化硬件；仅启用ROS timed，SDK白名单为空。操作者确认物理限制后手动执行，不自动配置真机。旧Ruckig接口不改动。

## 通过 ROS 设置和查询 MPC 模式

`set_mpc_control_mode(mode)` 和 `get_mpc_control_mode()` 经 `MpcMixin` 和 `MpcRosManager` 调用轮式适配器的 ROS 1 服务，无需 SDK。

| `mode` | 名称 |
|---|---|
| 0 | `NoControl` |
| 1 | `ArmOnly` |
| 2 | `BaseOnly` |
| 3 | `BaseArm` |

`set_mpc_control_mode(mode)` 只接受表中的整数。节点支持先解析 JSON 再校验。服务接受设置时返回成功，`Result.data` 为 `None`。实际控制分支取决于固件如何使用模式值。

`get_mpc_control_mode()` 查询成功时，`Result.data` 包含 `mode` 和 `name`，例如 `{"mode": 1, "name": "ArmOnly"}`。服务拒绝、调用异常或返回无效模式时直接返回失败。查询节点默认写入黑板键 `mpc_control_mode`，初始化时将该键清空为 `None`，成功查询后才写入结果。每次 Skill 或节点初始化后的首次执行发起服务调用，后续执行复用同一次调用的完整结果。查找服务时最多等待 5 秒，调用耗时由服务响应决定。

兼容调用 `get_mpc_control_mode_cached()` 返回 `Optional[int]`，轮式 ROS 1 适配器读取本地缓存，ROS 2 适配器保留原有查询行为。

轮式适配器默认启用 `timed`、`torso`、`mpc` 和 `arm` ROS 管理器。只测试 MPC 模式时，可以配置 `ros_managers_whitelist=["mpc"]` 和 `sdk_managers_whitelist=[]`。应用负责初始化 ROS 节点。

`apps/test_internal` 的 `adapters`、`skills` 和 `nodes` 各提供 `set_mpc_control_mode.py` 和 `get_mpc_control_mode.py`。设置脚本的 `TARGET_MODE` 默认为 `None`，由操作者确认后填写。节点人工测试需要连接 ROS 服务。公共配置与校验见 `apps/test_internal/_mpc_test.py`。
