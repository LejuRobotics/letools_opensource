from abc import abstractmethod
from typing import Any, Callable, Dict, List, Optional

from ..domain.camera import ColorFrameBuffer
from ..domain.chassis_options import MoveToTargetOptions
from ..domain.result import Result
from .legacy.hardware import LegacyHardware


class IHardware(LegacyHardware):
    """硬件适配器的统一接口。存量接口从LegacyHardware继承。"""

    # 连接管理与感知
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

    # 只有显式支持连续帧缓存的实现才接收 frame_buffer，兼容旧版适配器。
    supports_tag_frame_buffer: bool = False

    def detect_tag(self, config: Dict[str, Any], after_timestamp: Optional[float] = None,
                   *, deadline: Optional[float] = None,
                   frame_buffer: Optional[ColorFrameBuffer] = None) -> Result:
        """在 camera_name 命名空间读取一帧，检测 tag_id 列表中的候选标签。

        至少一个目标可见时，按请求顺序返回本帧命中的 List[TagDetection[TagPoseDeg]]。
        pose_in_camera（相机光学系）和 pose_in_world（target_frame）均为
        [x, y, z, yaw, pitch, roll]（m/deg）。需要弧度时调用位姿的 to_pose6d()。
        本帧未命中任何候选标签时返回 NO_TAG。

        CAMERA_UNAVAILABLE 表示无相机或未订阅指定相机。NO_FRAME 表示等待图像或内参。
        after_timestamp 与缓存帧的时间戳相同则返回 NO_NEW_FRAME。
        NO_TAG 和 TF_UNAVAILABLE 表示已处理一帧，data['timestamp'] 为该帧采集时间。
        deadline 为 time.monotonic() 的截止时刻，用于限制本帧等待 TF 的时长。
        frame_buffer 是本轮判稳专用的有界队列。支持连续取帧的适配器在解码和
        等待 TF 期间保留后续 RGB 帧。省略时仍然只读最新帧。
        """
        return Result.fail("当前硬件适配器不支持相机帧 AprilTag 检测")

    # 底盘控制。导航能力可选，未实现的适配器返回失败。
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

    def get_chassis_battery(self) -> Result:
        """非阻塞读取底盘电量，尚无新鲜数据时返回 BATTERY_PENDING。

        成功时 data['percentage'] 为 0 到 100 的百分数，data['received_at']
        为接收这帧反馈时的本机 time.monotonic() 秒数。
        """
        return Result.fail("当前 Hardware Adapter 不支持底盘电量查询")

    def prepare_chassis_charge(self, *, wait_for_undock: bool = False) -> Result:
        """在切换控制权前检查回充服务和反馈。

        wait_for_undock=True 时还需支持自动退桩监测。确认开始充电后可直接
        调用 check_chassis_undock，整个回充过程由 close_chassis_charge 统一清理。
        """
        return Result.fail("当前 Hardware Adapter 不支持底盘回充预检")

    def charge_chassis(self, *, cancelled: Optional[Callable[[], bool]] = None) -> Result:
        """提交一次自主回充。写入前复核取消信号，成功仅表示底盘受理。"""
        return Result.fail("当前 Hardware Adapter 不支持底盘自动回充")

    def check_chassis_charge(self) -> Result:
        """查询本次回充进度，data['charging'] 为 True 表示已确认开始充电。"""
        return Result.fail("当前 Hardware Adapter 不支持底盘充电查询")

    def close_chassis_charge(self) -> Result:
        """释放本次回充的反馈资源，保持充电和底盘控制模式。"""
        return Result.fail("当前 Hardware Adapter 不支持底盘回充清理")

    def start_chassis_undock_monitor(self) -> Result:
        """独立启动只读监测，与回充会话互斥。成功后须调用 close_chassis_undock_monitor。"""
        return Result.fail("当前 Hardware Adapter 不支持自动退桩监测")

    def check_chassis_undock(self) -> Result:
        """读取本次充电后的自动退桩进度。等待有效反馈时返回 UNDOCK_PENDING。

        data 包含 percentage、received_at、undock_started_at 和 undocked。
        嘉腾还返回首次满电时间 full_at。时间均为本机单调时钟秒数，
        未观察到满电或退桩时，对应时间为 None。
        """
        return Result.fail("当前 Hardware Adapter 不支持自动退桩监测")

    def close_chassis_undock_monitor(self) -> Result:
        """仅释放独立启动的只读订阅，不改变充电、运动或控制模式。"""
        return Result.fail("当前 Hardware Adapter 不支持自动退桩监测")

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

    # 躯干、控制模式与联动规划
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

    # 手臂控制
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

    # 跟踪焦点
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

    # 头部控制
    def set_head_pose(self, yaw: float, pitch: float) -> Result:
        """发送头部姿态 yaw/pitch（deg）。"""
        return Result.fail("当前 Hardware Adapter 不支持 set_head_pose")

    def get_head_pose(self) -> Result:
        """获取头部姿态 yaw/pitch（deg）。"""
        return Result.fail("当前 Hardware Adapter 不支持 get_head_pose")

    # 可选的末端误差查询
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
