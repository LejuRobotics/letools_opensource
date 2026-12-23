from abc import ABC, abstractmethod
from typing import Any, List, Dict, Optional, Union
from ..domain.result import Result
from ..domain.pose import Pose6D
from ..domain.enums import FrameType, MPCControlMode, ArmSide
from ..domain.dhpg import DhpgState
from ..domain.end_effector import DualGripperCommand, GripperCommand, HandFingerCommand, SG100HandCommand
from ..domain.chassis_options import MoveToTargetOptions
from ..domain.ik import IkSolveRequest

class IHardware(ABC):
    """
    乐聚轮臂机器人硬件抽象层接口。
    屏蔽底层 ROS 话题发布或 SDK 调用的差异，为上层 Skill 提供统一控制入口。
    """

    # --- 1. 连接管理 ---
    @abstractmethod
    def initialize(self) -> Result:
        """初始化硬件连接（如启动 ROS Node 或连接 SDK）"""
        pass

    @abstractmethod
    def shutdown(self) -> Result:
        """断开连接并释放资源"""
        pass

    @property
    @abstractmethod
    def is_connected(self) -> bool:
        """检查当前连接状态"""
        pass

    def detect_tag(self, config: Dict[str, Any], after_timestamp: Optional[float] = None,
                   *, deadline: Optional[float] = None) -> Result:
        """在 camera_name 命名空间读取一帧，检测 tag_id 列表中的候选标签。

        至少一个目标可见时，按请求顺序返回本帧命中且已对齐到 target_frame 的 List[TagDetection]。
        本帧未命中任何候选标签时返回 NO_TAG。

        CAMERA_UNAVAILABLE 表示无相机或未订阅指定相机。NO_FRAME 表示等待图像或内参。
        after_timestamp 与缓存帧的时间戳相同则返回 NO_NEW_FRAME。
        NO_TAG 和 TF_UNAVAILABLE 表示已处理一帧，data['timestamp'] 为该帧采集时间。
        deadline 为 time.monotonic() 的截止时刻，用于限制本帧等待 TF 的时长。
        """
        return Result.fail("当前硬件适配器不支持相机帧 AprilTag 检测")

    # --- 2. 底盘与躯干控制 ---
    @abstractmethod
    def send_base_velocity(self, vx: float, vy: float, vyaw: float, frame: FrameType = FrameType.LOCAL) -> Result:
        """底盘速度控制。支持本体坐标系和世界坐标系。

        .. note:: 角度单位由适配器的 ``angle_unit`` 配置决定，默认为度（deg）。Pose6D 对象内部始终使用弧度。
        """
        pass

    @abstractmethod
    def send_base_pose(self, x: float, y: float, yaw: float, frame: FrameType = FrameType.WORLD) -> Result:
        """底盘位置控制。

        .. note:: 角度单位由适配器的 ``angle_unit`` 配置决定，默认为度（deg）。Pose6D 对象内部始终使用弧度。
        """
        pass

    # 以下导航接口属于可选硬件能力，因此提供默认失败实现，避免没有导航底盘的
    # Hardware Adapter 被迫实现无意义的空方法。支持导航的 Adapter 应覆盖它们。
    def move_chassis_relative(
        self,
        x: float,
        y: float,
        theta: float,
        options: Optional[MoveToTargetOptions] = None,
    ) -> Result:
        """在底盘本体坐标系下提交相对导航任务。"""
        return Result.fail("当前 Hardware Adapter 不支持底盘相对导航")

    def move_chassis_to_target(
        self,
        x: float,
        y: float,
        theta: float,
        options: Optional[MoveToTargetOptions] = None,
    ) -> Result:
        """在地图坐标系下提交绝对目标导航任务。"""
        return Result.fail("当前 Hardware Adapter 不支持底盘地图导航")

    def check_chassis_arrived(
        self,
        task_id: str,
        blocking: bool = True,
        timeout: float = 20.0,
    ) -> Result:
        """查询底盘导航任务，成功时 ``data['arrived']`` 为布尔值。"""
        return Result.fail("当前 Hardware Adapter 不支持导航到达查询")

    def set_chassis_external_control(self, enable: bool) -> Result:
        """切换底盘控制权；True 为外部控制，False 为导航控制。"""
        return Result.fail("当前 Hardware Adapter 不支持底盘控制权切换")

    def get_chassis_external_control_state(
        self,
        timeout: float = 3.0,
    ) -> Result:
        """读取底盘当前是否处于外部控制模式。"""
        return Result.fail("当前 Hardware Adapter 不支持底盘控制权状态查询")

    def set_chassis_control_mode(self, mode: int) -> Result:
        """请求底盘控制模式。0 为底盘导航，1 为外部控制。"""
        return Result.fail("当前 Hardware Adapter 不支持底盘控制模式切换")

    def get_chassis_control_mode(self, timeout: float = 3.0) -> Result:
        """读取当前底盘控制模式，成功时 ``data['mode']`` 为 0 或 1。"""
        return Result.fail("当前 Hardware Adapter 不支持底盘控制模式查询")

    def move_chassis(
        self,
        mode: str,
        x: float,
        y: float,
        theta: float,
        options: Optional[MoveToTargetOptions] = None,
    ) -> Result:
        """提交本体相对或地图绝对目标，x/y 为米，theta 为度。

        成功时 ``data['task_id']`` 为任务 ID。
        """
        return Result.fail("当前 Hardware Adapter 不支持底盘原生导航")

    def start_chassis_velocity(
        self, vx: float, vy: float, wz: float, duration_sec: float, rate_hz: float = 100.0
    ) -> Result:
        """限时发布本体速度，vx/vy 为 m/s，wz 为 rad/s，成功时返回 motion_id。"""
        return Result.fail("当前 Hardware Adapter 不支持底盘原生速度控制")

    def get_chassis_velocity_status(self, motion_id: str) -> Result:
        """查询速度控制。``running`` 表示仍在发布，结束结果含 ``cancelled``。"""
        return Result.fail("当前 Hardware Adapter 不支持底盘原生速度状态查询")

    def stop_chassis_velocity(self, motion_id: str) -> Result:
        """停止指定的速度控制并发布零速。"""
        return Result.fail("当前 Hardware Adapter 不支持停止底盘原生速度控制")

    @abstractmethod
    def send_torso_pose(self, pose: Pose6D) -> Result:
        """躯干相对基座的位姿控制 (x, z, pitch, yaw)。"""
        pass

    @abstractmethod
    def get_torso_initial_pose(self) -> Result:
        """获取躯干初始位姿。

        Returns:
            Result: 成功时 data 包含 {'position': [x,y,z], 'euler': [yaw,pitch,roll]}
        """
        pass

    def set_torso_joint(self, joint: List[float]) -> Result:
        """单帧发送4维[knee, leg, waist_pitch, waist_yaw]，固定deg。

        不受angle_unit影响，不切模式、不插值、不等待到位。
        成功仅表示SDK发送成功；控制前置条件由调用方负责。
        """
        return Result.fail("当前 Hardware Adapter 不支持 set_torso_joint")

    def set_torso_pose(self, pose: List[float]) -> Result:
        """单帧发送[x,z,yaw,pitch]，固定m/deg。

        SDK参数顺序由Adapter转换；不切模式、坐标系或做TF变换。
        位姿参考语义沿用控制器当前配置，Adapter固定y=0、roll=0。
        不插值、不等待到位，也不保证单帧足以完成整个运动。
        """
        return Result.fail("当前 Hardware Adapter 不支持 set_torso_pose")

    def set_mpc_control_mode(self, mode: int) -> Result:
        """ROS服务单次设置，成功表示接受，不证明控制行为生效；不改其他项。"""
        return Result.fail("当前 Hardware Adapter 不支持 set_mpc_control_mode")

    def get_mpc_control_mode(self) -> Result:
        """ROS实时查询；data={"mode": int, "name": str}，无本地缓存回退。"""
        return Result.fail("当前 Hardware Adapter 不支持 get_mpc_control_mode")

    def timed_torso_ruckig_params(
        self, mode: str, velocity_max: List[float], acceleration_max: List[float],
        jerk_max: List[float], velocity_min: Optional[List[float]] = None,
        acceleration_min: Optional[List[float]] = None, is_sync: bool = True,
    ) -> Result:
        """设置持久规划限制，不发送目标、不切模式；成功仅表示服务接受。

        pose: [x,z,yaw,pitch]，m/deg的一阶/二阶/三阶时间导数；joint:4关节deg导数。
        最大值正、下界负，None下界取对应-max；并非硬件安全限值，不自动恢复。
        """
        return Result.fail("当前 Hardware Adapter 不支持 timed_torso_ruckig_params")

    def get_torso_pose(self) -> Result:
        """当前waist_yaw_link相对base_link的TF反馈。

        data={pose:[x,z,yaw,pitch], frame:'base_link', link:'waist_yaw_link', source:'tf'}，
        固定m/deg；不保证反馈首帧或新鲜度，不查询目标/初始姿态替代反馈。
        """
        return Result.fail("当前 Hardware Adapter 不支持 get_torso_pose")

    def get_torso_pose_initial(self) -> Result:
        """ROS初始姿态服务，data={pose:[x,z,yaw,pitch], frame:None, source:'initial_service'}。

        公开固定m/deg，服务无frame字段，不伪称已做坐标转换或读取当前反馈。
        """
        return Result.fail("当前 Hardware Adapter 不支持 get_torso_pose_initial")

    def reset_torso(self) -> Result:
        """ROS复位请求；成功表示接受，data={accepted:True, estimated_time:float或None}。

        预计时长来自服务文本，不是到位确认；不额外切模式或等待完成。
        """
        return Result.fail("当前 Hardware Adapter 不支持 reset_torso")

    def get_torso_joint(self) -> Result:
        """读取4关节[knee,leg,waist_pitch,waist_yaw]反馈，固定deg。

        Result.data为4维列表；SDK缓存不保证首帧或新鲜度，不用于证明到位。
        """
        return Result.fail("当前 Hardware Adapter 不支持 get_torso_joint")

    def set_torso_joint_traj(self, joint_traj: List[List[float]], total_time: float) -> Result:
        """同步调用SDK TorsoAPI执行4维deg轨迹，至少一个关键帧。

        SDK自动插入当前反馈起点、请求MPC ArmOnly并按总时长100Hz重采样。
        total_time至少0.01秒；调用阻塞，不恢复模式，不保证逐帧接收或到位。
        成功data=None，取消Skill不能停止已经运行的SDK同步循环。
        """
        return Result.fail("当前 Hardware Adapter 不支持 set_torso_joint_traj")

    def timed_torso_joint(
        self, joint: List[float], desire_time: Optional[float] = None,
        is_sync: bool = True,
    ) -> Result:
        """固定deg的4关节目标，MultiCmd planner3；返回规划actual_time。

        is_sync仅控制规划时长同步；Adapter不切模式、不插值或等待到位。
        """
        return Result.fail("当前 Hardware Adapter 不支持 timed_torso_joint")

    def timed_torso_pose(
        self, pose: List[float], desire_time: Optional[float] = None,
        is_sync: bool = True,
    ) -> Result:
        """固定m/deg的[x,z,yaw,pitch]目标，MultiCmd planner2。

        只提交四分量，不暴露y/roll或做TF变换；参考语义沿用控制器。
        返回规划actual_time，不切模式、不等待到位。
        """
        return Result.fail("当前 Hardware Adapter 不支持 timed_torso_pose")

    def timed_multi_command(
        self, commands: List[dict], desire_time: Optional[float] = None, is_sync: bool = True,
    ) -> Result:
        """单次提交一个躯干目标和至少一侧手臂目标，位置 m、角度 deg。

        每项含 planner_index、cmd_vec 及可选 desire_time，缺省时使用批次时长。
        躯干 2/3 选一项，左臂 4/6/8 和右臂 5/7/9 各选至多一项。
        双侧末端位姿使用同一坐标系；任一坐标系的末端位姿可与对侧关节目标组合。
        is_sync 同步规划时长，Result.data.actual_time 为服务返回的规划秒数。
        """
        return Result.fail("当前 Hardware Adapter 不支持 timed_multi_command")

    # --- 3. 手臂运动控制 ---
    @abstractmethod
    def send_ee_pose(self, side: ArmSide, pose: Pose6D, frame: FrameType = FrameType.WORLD) -> Result:
        """单臂手部笛卡尔位姿控制。
        
        :param side: 手臂侧 (LEFT/RIGHT)
        :param pose: 目标位姿
        :param frame: 坐标系类型
        :return: Result
        """
        pass

    @abstractmethod
    def send_both_ee_poses(self, left_pose: Pose6D, right_pose: Pose6D, frame: FrameType = FrameType.WORLD) -> Result:
        """双臂手部笛卡尔位姿控制（同时控制）。
        
        :param left_pose: 左手目标位姿
        :param right_pose: 右手目标位姿
        :param frame: 坐标系类型 (WORLD/LOCAL)
        :return: Result
        """
        pass

    def set_arm_joint(self, joint: List[float]) -> Result:
        """单次发送双臂14维关节目标（固定deg），不等待到位。

        顺序为左臂7个、右臂7个；不受 angle_unit 配置影响。
        """
        return Result.fail("当前 Hardware Adapter 不支持 set_arm_joint")


    def timed_arm_joint(
        self, left_arm_joint: Optional[List[float]] = None,
        right_arm_joint: Optional[List[float]] = None,
        desire_time: Optional[float] = None, is_sync: bool = True,
    ) -> Result:
        """控制器端multi关节目标，左右各7维deg，至少提供一侧，时长必填。

        左/右分别planner8/9；未提供不下发、不补零、不停止该侧已有运动。
        is_sync表示统一规划时长，不是等待物理完成；返回actual_time。
        """
        return Result.fail("当前 Hardware Adapter 不支持 timed_arm_joint")

    def timed_arm_pose(
        self, left_pose: Optional[List[float]] = None,
        right_pose: Optional[List[float]] = None,
        desire_time: Optional[float] = None, frame: str = "local", is_sync: bool = True,
    ) -> Result:
        """控制器端单/双臂末端目标：[x,y,z,yaw,pitch,roll]，固定m/deg。

        至少提供一侧，时长必填且大于0；local/base/base_link使用planner6/7，
        world/odom使用planner4/5。None表示不提交该侧，不补默认位姿或停止该侧。
        is_sync是规划时长同步，不是等待到位；返回服务actual_time。
        不主动切模式、设置控制流或等待运动完成，前置控制状态由调用方确认。
        """
        return Result.fail("当前 Hardware Adapter 不支持 timed_arm_pose")

    def set_arm_joint_traj(self, joint_traj: List[List[float]], total_time: float) -> Result:
        """至少两帧14维deg轨迹，SDK按总秒数重采样同步下发。

        返回只表示ArmAPI调用未抛异常，不保证逐帧接收或实测到位。
        不接收每帧时间点，不是控制器端TimedCmd服务。
        """
        return Result.fail("当前 Hardware Adapter 不支持 set_arm_joint_traj")

    def set_arm_pose_traj(
        self, left_traj: List[List[float]], right_traj: List[List[float]], total_time: float,
        frame: str = "local", direct_to_wbc: bool = True, back_default: bool = False,
    ) -> Result:
        """双臂等长6维m/deg轨迹，同步ArmAPI轮式执行，默认local。

        direct_to_wbc=True要求SDK切控制流；False不主动设置控制流。
        back_default=True恢复NoControl/ThroughFullBodyMpc，并非恢复原状态。
        """
        return Result.fail("当前 Hardware Adapter 不支持 set_arm_pose_traj")

    def set_arm_control_mode(self, control_mode: int) -> Result:
        """设置手臂模式：0固定、1AutoSwing、2外部控制。

        轮式 ROS 1 通过手臂模式服务提交请求。模式 1 可能触发运动，
        服务成功表示接受切换请求。复位等待由调用方编排。
        """
        return Result.fail("当前 Hardware Adapter 不支持 set_arm_control_mode")

    def get_arm_control_mode(self) -> Result:
        """查询手臂模式，data 包含 mode 和 name。

        0=ArmFixed，1=AutoSwing，2=ExternalControl。轮式 ROS 1 读取服务响应。
        """
        return Result.fail("当前 Hardware Adapter 不支持 get_arm_control_mode")

    def get_arm_ik_result(
        self, left_pose: List[float], right_pose: List[float], frame: str = "local",
        ik_frame: Optional[str] = None, joint: Optional[List[float]] = None,
    ) -> Result:
        """双臂6维m/deg目标求14维关节角（deg），只计算不发送。

        ik_frame 必须为IK模型基准对应的整机TF frame；joint为可选14维q0（deg）。
        不替换旧solve_ik的四元数/rad请求、主备服务与连续性策略。
        """
        return Result.fail("当前 Hardware Adapter 不支持 get_arm_ik_result")

    def get_arm_fk_result(
        self, joint: List[float], frame: str = "local", fk_frame: Optional[str] = None,
    ) -> Result:
        """给定14维关节角（deg）计算双臂6维位姿（m/deg），不读取关节反馈。

        fk_frame 必须为FK模型基准对应的整机TF frame；data为双臂位姿及来源信息。
        """
        return Result.fail("当前 Hardware Adapter 不支持 get_arm_fk_result")

    def get_arm_joint(self) -> Result:
        """读取双臂14维关节反馈缓存（deg），左臂7个、右臂7个。"""
        return Result.fail("当前 Hardware Adapter 不支持 get_arm_joint")

    def set_arm_pose(
        self, left_pose: List[float], right_pose: List[float], frame: str = "local",
    ) -> Result:
        """双臂必填位姿[x,y,z,yaw,pitch,roll]，位置m、角度deg；不等待。"""
        return Result.fail("当前 Hardware Adapter 不支持 set_arm_pose")

    def get_arm_pose(
        self, frame: str = "local", source: str = "tf", fk_frame: Optional[str] = None,
    ) -> Result:
        """读取双臂位姿（m/deg），source可选tf/fk，不静默回退。

        data包含left_pose、right_pose、frame、source；选择fk必须确认并提供
        FK输出对应的TF frame，缺少坐标转换时失败；缓存无新鲜度保证。
        """
        return Result.fail("当前 Hardware Adapter 不支持 get_arm_pose")

    @abstractmethod
    def send_arm_joint_trajectory(self, positions: List[float], time_sec: float = 0.0) -> Result:
        """手臂关节轨迹控制 (14个自由度)。

        .. note:: 角度单位由适配器的 ``angle_unit`` 配置决定，默认为度（deg）。Pose6D 对象内部始终使用弧度。
        """
        pass

    @abstractmethod
    def publish_arm_joint_setpoint(self, positions_deg: List[float]) -> Result:
        """发布一帧手臂关节设定点（14个自由度，非阻塞）。

        与 ``send_arm_joint_trajectory`` 的区别是**不等待**：只把这一帧的目标
        角度发到关节设定点话题，不订阅到达时间、不 sleep、不宣称关节已到位。
        逐帧流式下发（如 IK 伺服）用它；需要「下发-等到位」的场景仍用
        ``send_arm_joint_trajectory``。

        :param positions_deg: 14 个关节位置（度），顺序为
            [左臂 7 关节, 右臂 7 关节]，每臂
            [肩俯仰, 肩横滚, 肩偏航, 肘俯仰, 肘偏航, 腕俯仰, 腕横滚]
        :return: Result；``success`` 只表示发布调用完成，不代表控制器已收到
            该帧，也不代表关节已到位。异常按适配器既有约定转成失败结果。
        """
        pass

    @abstractmethod
    def send_leg_joint_command(self, positions: List[float]) -> Result:
        """腿部关节控制 (4个自由度)。

        .. note:: 角度单位由适配器的 ``angle_unit`` 配置决定，默认为度（deg）。Pose6D 对象内部始终使用弧度。
        """
        pass

    # --- 3.5 时序指令控制（高级功能）---
    @abstractmethod
    def send_timed_base_pose(self, x: float, y: float, yaw: float, 
                             desire_time: float, frame: FrameType = FrameType.WORLD) -> Result:
        """
        发送带时间参数的底盘位置指令。

        :param x: X轴目标位置（米）
        :param y: Y轴目标位置（米）
        :param yaw: 偏航角目标
        :param desire_time: 期望执行时间（秒）
        :param frame: 坐标系类型（WORLD=0, LOCAL=1）
        :return: Result，包含实际执行时间

        .. note:: 角度单位由适配器的 ``angle_unit`` 配置决定，默认为度（deg）。Pose6D 对象内部始终使用弧度。
        """
        pass

    @abstractmethod
    def send_timed_torso_pose(self, x: float, z: float, yaw: float, pitch: float,
                              desire_time: float) -> Result:
        """
        发送带时间参数的躯干位姿指令。

        :param x: X轴位移（米）
        :param z: Z轴位移（米）
        :param yaw: 偏航角
        :param pitch: 俯仰角
        :param desire_time: 期望执行时间（秒）
        :return: Result，包含实际执行时间

        .. note:: 角度单位由适配器的 ``angle_unit`` 配置决定，默认为度（deg）。Pose6D 对象内部始终使用弧度。
        """
        pass

    @abstractmethod
    def send_timed_leg_joint(self, joint_angles: List[float], 
                             desire_time: float) -> Result:
        """
        发送带时间参数的腿部关节指令。

        :param joint_angles: 关节角度列表 [j1, j2, j3, j4]
        :param desire_time: 期望执行时间（秒）
        :return: Result，包含实际执行时间

        .. note:: 角度单位由适配器的 ``angle_unit`` 配置决定，默认为度（deg）。Pose6D 对象内部始终使用弧度。
        """
        pass

    @abstractmethod
    def send_timed_left_arm_joint(self, joint_angles: List[float], 
                                  desire_time: float) -> Result:
        """
        发送带时间参数的左臂关节指令。

        :param joint_angles: 左臂7个关节角度
                           顺序: [肩俯仰, 肩侧摆, 肩偏航, 肘俯仰, 腕偏航, 腕俯仰, 腕滚转]
        :param desire_time: 期望执行时间（秒）
        :return: Result，包含实际执行时间

        .. note:: 角度单位由适配器的 ``angle_unit`` 配置决定，默认为度（deg）。Pose6D 对象内部始终使用弧度。
        """
        pass

    @abstractmethod
    def send_timed_right_arm_joint(self, joint_angles: List[float], 
                                   desire_time: float) -> Result:
        """
        发送带时间参数的右臂关节指令。

        :param joint_angles: 右臂7个关节角度
                           顺序: [肩俯仰, 肩侧摆, 肩偏航, 肘俯仰, 腕偏航, 腕俯仰, 腕滚转]
        :param desire_time: 期望执行时间（秒）
        :return: Result，包含实际执行时间

        .. note:: 角度单位由适配器的 ``angle_unit`` 配置决定，默认为度（deg）。Pose6D 对象内部始终使用弧度。
        """
        pass

    @abstractmethod
    def send_timed_multi_commands(self, commands: List[dict], 
                                  is_sync: bool = False) -> Result:
        """
        发送多条定时指令到移动机械臂（并发控制）。

        :param commands: 定时指令列表，每个元素为字典格式：
            {
                'planner_index': int,    # 规划器索引 (0-9)
                'desire_time': float,    # 期望执行时间（秒）
                'cmd_vec': List[float]   # 命令向量列表
            }
        :param is_sync: 多个规划器是否做时间同步
                        True: 同步模式，所有指令同时完成
                        False: 异步模式，各指令按各自时间执行
        :return: Result，包含实际执行时间和详细信息

        规划器索引说明：
            0: 底盘世界系位置运动 (3维: x, y, yaw)
            1: 底盘局部系位置运动 (3维: x, y, yaw)
            2: 躯干笛卡尔局部系运动 (4维: x, z, yaw, pitch)
            3: 下肢关节运动 (4维: joint1-4)
            4: 左臂笛卡尔世界系运动 (6维: x,y,z,yaw,pitch,roll)
            5: 右臂笛卡尔世界系运动 (6维: x,y,z,yaw,pitch,roll)
            6: 左臂笛卡尔局部系运动 (6维: x,y,z,yaw,pitch,roll)
            7: 右臂笛卡尔局部系运动 (6维: x,y,z,yaw,pitch,roll)
            8: 左臂上肢关节运动 (7维: joint1-7)
            9: 右臂上肢关节运动 (7维: joint1-7)

        .. note:: 角度单位由适配器的 ``angle_unit`` 配置决定，默认为度（deg）。Pose6D 对象内部始终使用弧度。
        """
        pass

    @abstractmethod
    def set_ruckig_planner_params(self, planner_index: int,
                                  is_sync: bool,
                                  velocity_max: List[float],
                                  acceleration_max: List[float],
                                  jerk_max: List[float],
                                  velocity_min: List[float] = None,
                                  acceleration_min: List[float] = None) -> Result:
        """
        设置Ruckig规划器参数（速度/加速度/急动度限制）。
        
        :param planner_index: 规划器索引 (0-9)
        :param is_sync: 是否同步模式
        :param velocity_max: 最大速度列表（需与规划器自由度匹配）
        :param acceleration_max: 最大加速度列表（需与规划器自由度匹配）
        :param jerk_max: 最大急动度列表（需与规划器自由度匹配）
        :param velocity_min: 最小速度列表（可选，默认为 -velocity_max）
        :param acceleration_min: 最小加速度列表（可选，默认为 -acceleration_max）
        :return: Result，包含设置结果和详细消息
        
        规划器索引说明：
            0: 底盘位置运动 (3维)
            1: 底盘速度运动 (3维)
            2: 躯干笛卡尔运动 (4维: x, z, yaw, pitch)
            3: 下肢关节运动 (4维)
            4: 左臂笛卡尔运动 (6维)
            5: 右臂笛卡尔运动 (6维)
            6: 左臂关节运动 (7维)
            7: 右臂关节运动 (7维)
            8: 左臂上肢关节运动 (7维) - 与时序指令相同
            9: 右臂上肢关节运动 (7维) - 与时序指令相同
        """
        pass

    @abstractmethod
    def set_offline_trajectory(self, trajectories: List[dict]) -> Result:
        """
        设置多条离线定时轨迹到移动机械臂（预定义复杂轨迹）。
        
        :param trajectories: 离线轨迹列表，每个元素为字典格式：
            {
                'planner_index': int,       # 规划器索引 (0:左臂笛卡尔, 1:右臂笛卡尔, 2:躯干)
                'frame': int,               # 坐标系 (0:世界系, 1:局部系)
                'timed_traj': List[dict]    # 定时轨迹点列表
            }
            其中 timed_traj 的每个点为：
            {
                'desire_time': float,       # 期望执行时间(秒), 第一帧必须为0
                'cmd_vec': List[float]      # 命令向量，左/右臂6维, 躯干4维
            }
        :return: Result，包含设置结果和详细消息
        
        注意事项：
        - 第一帧时间必须为0
        - 时间必须严格递增
        - 命令向量维度必须与规划器匹配
        - 设置后需调用 enable_offline_trajectory() 启动执行
        """
        pass

    @abstractmethod
    def enable_offline_trajectory(self, enable: bool) -> Result:
        """
        启用或禁用离线轨迹功能。
        
        :param enable: True启用离线轨迹，False禁用离线轨迹
        :return: Result，包含设置结果和详细消息
        """
        pass

    @abstractmethod
    def check_ik_accessibility(self, is_left: bool,
                               is_local: bool,
                               is_whole_body: bool,
                               pose_desired: List[float],
                               total_time_desired: float = 1.0,
                               max_attempts: int = 5,
                               linear_error_max: float = 0.005,
                               angular_error_max: float = 0.05) -> Result:
        """
        检查移动机械臂的目标位姿是否可达（IK逆运动学求解）。
        
        :param is_left: 是否为左臂 (True: 左臂, False: 右臂)
        :param is_local: 是否使用局部坐标系 (True: 局部, False: 世界)
        :param is_whole_body: 是否使用全身运动 (True: 全身, False: 仅手臂)
        :param pose_desired: 期望位姿 [x, y, z, yaw, pitch, roll] (6维向量)
        :param total_time_desired: 期望求解总时间（秒）
        :param max_attempts: 最大求解尝试次数
        :param linear_error_max: 最大允许线位移误差（米）
        :param angular_error_max: 最大允许角位移误差（弧度）
        :return: Result，包含可达性检查结果和IK解
                 data字段包含:
                 - success: 是否可达（精确IK解满足误差要求）
                 - best_linear_error: 最优解的线位移误差
                 - best_angular_error: 最优解的角位移误差
                 - q_best: 最优关节角度（精确IK解）
                 - pos_priority_access: 位置优先零空间解是否满足要求
                 - pos_priority_linear_error: 位置优先解的线位移误差
                 - pos_priority_angular_error: 位置优先解的角位移误差
                 - q_pos_priority_best: 位置优先解的关节角度
        """
        pass

    # --- 3.6 IK 与几何查询 ---
    @abstractmethod
    def get_arm_joint_positions(self) -> Result:
        """获取当前 14 个手臂关节角度（弧度）。

        :return: Result，data 为 14 维列表（弧度），顺序为
            [左臂 7 关节, 右臂 7 关节]，每臂
            [肩俯仰, 肩横滚, 肩偏航, 肘俯仰, 肘偏航, 腕俯仰, 腕横滚]

        .. note:: 与 ``send_arm_joint_trajectory`` 不同，本方法返回**弧度**，
           不随适配器的 ``angle_unit`` 变化。
        """
        pass

    @abstractmethod
    def solve_ik(self, request: IkSolveRequest) -> Result:
        """双臂 IK 求解（一次请求同时求左右臂）。

        位姿为 IK 模型根坐标系（轮臂为 ``waist_yaw_link``）下的四元数位姿。
        实现应在主服务失败、或解相对 q0 的关节跳变超过
        ``request.max_joint_step_deg`` 时自动回退到备用服务。

        :param request: 含左右目标位姿与 q0 初值的求解请求
        :return: Result，data 为 ``core.domain.ik.IkSolution``
                 （14 维关节角、服务端 FK 的双手位姿、耗时）
        """
        pass

    @abstractmethod
    def get_transform(self, target_frame: str, source_frame: str,
                      timeout: float = 0.2) -> Result:
        """查询 ``source_frame`` 在 ``target_frame`` 下的位姿。

        :param target_frame: 目标坐标系（如 ``odom``）
        :param source_frame: 源坐标系（如 ``zarm_l7_end_effector``）
        :param timeout: TF 查询超时（秒）
        :return: Result，data 为 ``core.domain.transform.Transform``
                 （position [x,y,z] 米 + orientation [qx,qy,qz,qw]）
        """
        pass

    @abstractmethod
    def check_joint_path(self, start_q14: List[float], goal_q14: List[float],
                         sampling_deg: float = 3.0, timeout: float = 5.0) -> Result:
        """检查一段 14 关节直线插值路径是否有效（MoveIt 碰撞校验）。

        插值与采样（按单关节最大变化 ``sampling_deg`` 切片）由适配器内部完成，
        调用方只给起点、终点。

        :param start_q14: 起点关节角（弧度，14 维）
        :param goal_q14: 终点关节角（弧度，14 维）
        :param sampling_deg: 相邻采样点的单关节最大变化（度）
        :param timeout: 等待 /joint_states 与服务的超时（秒）
        :return: Result，服务调用成功时 data 含
                 ``valid``（路径是否有效）、``samples``（采样点数）、
                 ``invalid_index``（首个无效采样点下标，仅无效时）、
                 ``contacts``（接触详情，仅无效时）。
                 **路径无效不算调用失败**：``success`` 只表示"判定得出来"。
        """
        pass

    # --- 4. 模式与服务调用 ---
    @abstractmethod
    def set_mpc_mode(self, mode: MPCControlMode) -> Result:
        """切换移动操作机器人的 MPC 控制模式。"""
        pass

    @abstractmethod
    def enable_quick_mode(self, enable: bool) -> Result:
        """启用或禁用手臂/下肢快速模式（绕过 MPC 直接控制电机）。"""
        pass

    @abstractmethod
    def set_focus_ee(self, focus_ee: bool = True) -> Result:
        """
        设置笛卡尔跟踪焦点 (latch 话题 /mobile_manipulator_focus_ee)。

        :param focus_ee: True=跟踪末端（MPC 主动调整躯干提升末端精度），
                         False=跟踪躯干（末端不可扭曲躯干）
        :return: Result

        .. note:: 轮臂末端独立控制场景下，初始化时应置 False（躯干/底盘保持不动）。
        """
        pass

    @abstractmethod
    def set_focus_z(self, focus_z: bool = True) -> Result:
        """
        设置 Z 轴方向移动的跟随焦点 (latch 话题 /mobile_manipulator_focus_z)。

        :param focus_z: True=跟踪 Z 轴焦点，False=不跟踪
        :return: Result
        """
        pass

    # --- 5. 末端执行器控制 ---
    @abstractmethod
    def control_end_effector(
        self,
        side: ArmSide,
        cmd: Union[GripperCommand, DualGripperCommand, HandFingerCommand, SG100HandCommand],
    ) -> Result:
        """统一控制末端执行器（夹爪或灵巧手）。"""
        pass

    # --- 5.5 头部控制 ---
    def set_head_pose(self, yaw: float, pitch: float) -> Result:
        """发送头部姿态 yaw/pitch（deg）。"""
        return Result.fail("当前 Hardware Adapter 不支持 set_head_pose")

    def get_head_pose(self) -> Result:
        """获取头部姿态 yaw/pitch（deg）。"""
        return Result.fail("当前 Hardware Adapter 不支持 get_head_pose")

    @abstractmethod
    def control_head(self, yaw: float, pitch: float) -> Result:
        """
        控制头部姿态

        :param yaw: 偏航角
        :param pitch: 俯仰角
        :return: Result

        .. note:: 角度单位由适配器的 ``angle_unit`` 配置决定，默认为度（deg）。Pose6D 对象内部始终使用弧度。
        """
        pass

    # --- 5.6 手臂管理 ---
    @abstractmethod
    def arm_reset(self) -> Result:
        """
        手臂归位到初始姿态
        
        :return: Result
        """
        pass

    # --- 5.7 末端期望力控制 ---
    @abstractmethod
    def set_ee_force(self, side: ArmSide,
                     force_kg: tuple = (0.0, 0.0, 0.0),
                     torque: tuple = (0.0, 0.0, 0.0)) -> Result:
        """
        设置末端期望力（3D 力 + 3D 力矩）

        通过 ROS 话题 /desired_ee_force/{left,right} 发布 WrenchStamped。
        对齐源脚本 LBForceController.set_desired_ee_force()。
        力的方向以机器人本体为参考坐标系。

        :param side: 手臂侧 (LEFT / RIGHT / BOTH)
        :param force_kg: 3D 力向量 (fx, fy, fz)，单位 kg，内部 ×9.8 转 N
        :param torque: 3D 力矩向量 (tx, ty, tz)，单位 Nm
        :return: Result
        """
        pass

    @abstractmethod
    def set_ee_force_both(self,
                          left_force_kg: tuple = (0.0, 0.0, 0.0),
                          right_force_kg: tuple = (0.0, 0.0, 0.0),
                          left_torque: tuple = (0.0, 0.0, 0.0),
                          right_torque: tuple = (0.0, 0.0, 0.0)) -> Result:
        """
        分别设置左右手末端期望力

        :param left_force_kg: 左手 3D 力向量 (fx, fy, fz)，单位 kg
        :param right_force_kg: 右手 3D 力向量 (fx, fy, fz)，单位 kg
        :param left_torque: 左手 3D 力矩向量 (tx, ty, tz)，单位 Nm
        :param right_torque: 右手 3D 力矩向量 (tx, ty, tz)，单位 Nm
        :return: Result
        """
        pass

    @abstractmethod
    def clear_ee_force(self, side: ArmSide = None) -> Result:
        """
        清除末端期望力（设为零）

        对齐源脚本 LBForceController.clear_desired_ee_force()。

        :param side: 手臂侧 (LEFT / RIGHT / BOTH)，None 表示双手
        :return: Result
        """
        pass

    @abstractmethod
    def set_external_wrench(self, side: ArmSide,
                            force_n: tuple = (0.0, 0.0, 0.0),
                            torque: tuple = (0.0, 0.0, 0.0)) -> Result:
        """
        设置仿真外力

        通过 ROS 话题 /external_wrench/{left_hand,right_hand} 发布 Wrench。
        对齐源脚本 LBForceController.set_external_wrench()。

        :param side: 手臂侧 (LEFT / RIGHT / BOTH)
        :param force_n: 3D 力向量 (fx, fy, fz)，单位 N
        :param torque: 3D 力矩向量 (tx, ty, tz)，单位 Nm
        :return: Result
        """
        pass

    @abstractmethod
    def clear_external_wrench(self, side: ArmSide = None) -> Result:
        """
        清除仿真外力

        :param side: 手臂侧 (LEFT / RIGHT / BOTH)，None 表示双手
        :return: Result
        """
        pass

    @abstractmethod
    def enable_force_empty_detect(self, enable: bool) -> Result:
        """
        启用或禁用挥空检测

        通过 ROS 话题 /enable_force_empty_detact 发布 Bool（latch）。
        对齐源脚本 LBForceController.enable_force_empty_detact()。

        :param enable: True=启用, False=禁用
        :return: Result
        """
        pass

    @abstractmethod
    def set_contact_force_params(self, transition_time: float,
                                 interpolation_speed: float) -> Result:
        """
        设置接触力插值参数

        通过 ROS 服务 /set_contact_force_params 配置。
        对齐源脚本 LBForceController.set_contact_force_params()。

        :param transition_time: 过渡时间（秒）
        :param interpolation_speed: 插值速度（N/s）
        :return: Result
        """
        pass

    # --- 6. 状态反馈 ---
    @abstractmethod
    def get_reach_time(self, topic_type: str) -> Optional[float]:
        """
        获取指令预计到达时间 (秒)。
        
        :param topic_type: 话题类型
            - 'cmd_pose': 底盘位置
            - 'torso_pose': 躯干位姿
            - 'arm_joint': 手臂关节
            - 'leg_joint': 腿部关节
            - 'arm_ee': 手臂末端
        :return: 预计到达时间（秒），如果未收到则返回 None
        """
        pass
    @abstractmethod
    def get_mpc_observation(self) -> Optional[Dict]:
        """获取MPC观测状态"""
        pass
    
    @abstractmethod
    def get_mpc_control_mode_cached(self) -> Optional[int]:
        """获取当前MPC控制模式"""
        pass
    
    @abstractmethod
    def get_body_acceleration(self) -> Optional[Dict]:
        """获取本体加速度"""
        pass
    
    @abstractmethod
    def get_joint_torque(self) -> Optional[Dict]:
        """获取关节力矩"""
        pass
    
    @abstractmethod
    def get_ee_poses(self) -> Optional[Dict]:
        """获取末端执行器位姿"""
        pass

    def get_ee_pose_reach_error(self, is_left: bool) -> Result:
        """
        查询末端位姿到达静差 (服务 /mobile_manipulator_ee_pose_reach_error)。

        :param is_left: True=左臂，False=右臂
        :return: Result
            - success: 仅在末端模式且期望位姿不再更新时为 True
            - data['err_vector']: 6 维误差 [x, y, z, yaw, pitch, roll]
              位置误差（米），姿态误差（弧度，ZYX 欧拉角顺序）
            - message: 详细信息

        .. note:: 可选兼容契约，ROS1轮式实现已移除；ROS2实现保留。
        """
        return Result.fail("当前 Hardware Adapter 不支持 get_ee_pose_reach_error")

    # Optional DHPG commands and feedback for adapters with a supported gripper.
    def set_dhpg_pos(
        self,
        left_position_pct: float,
        right_position_pct: float,
        speed: Optional[float] = None,
        current: Optional[float] = None,
    ) -> Result:
        """Publish both DHPG targets once, with optional speed (%) and current (A)."""
        return Result.fail('DHPG is unsupported', error_code='DHPG_UNAVAILABLE')

    def get_dhpg_state(self) -> Optional[DhpgState]:
        """读取最近一次有效双爪反馈。反馈尚不可用时返回 None。"""
        return None
