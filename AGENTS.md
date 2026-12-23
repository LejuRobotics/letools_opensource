# AGENTS.md

本文件面向在本仓库工作的 AI 编码代理，公开仓库和私有仓库都读这份。
本文件入库，因此在每个任务 worktree 里都可见。
改本文件前，数字和路径以正文点名的源文件为准。
若存在 [`docs_internal/AGENTS.md`](docs_internal/AGENTS.md)，内部边界以那份为准，本文件仍然生效。

## 0. 硬边界（先读，违反即回退）

- **合并通过 MR。** 代理不主动 push、不主动创建 MR。用户或任务单明确要求时再提交或开 MR。
- **不下发真机指令。** 真机测试由人执行。场景 JSON、技能参数里的关节角、位姿、速度只能用人给出的数。
- **一个分支同时只能被一个 worktree 检出。** ROS 的 `build/` `devel/` 在源树内，多任务并行必须一任务一个 `git worktree`，不能靠 `git checkout` 切分支。
- **不要 `cp -r` 整仓**做实验或备份：原地改 + `git checkout --` 还原，或 `git worktree add --detach`，或 `git archive | tar -x -C /tmp`。

## 1. 这是什么

LeTools 是乐聚夸父人形机器人的 Python 技能工具链框架，支持轮式（`leju_wheeled`）和足式（`leju_bipedal`）两种平台，提供从硬件驱动到行为树任务编排的分层抽象。
技术栈：**ROS 1 (Noetic)** + **PyTrees 行为树** + **Kuavo Humanoid SDK**（git 子模块，位于 `drivers/leju/kuavo_humanoid_sdk`）。ROS 2 适配器在 `adapters/hardware_ros2/`。

## 2. 环境

下面的命令在 **Linux** 上执行。仓库可以在 Windows 上改代码；`source setup.bash`、`pytest` 和行为树入口在 Linux 上跑。代理默认用 `--dry-run` 验证，不自己起 roscore，也不给真机发指令。

```bash
export PYTHONPATH=$PWD:$PYTHONPATH
source infrastructure/ros_packages/devel/setup.bash   # ROS 消息包 (kuavo_msgs, ocs2_msgs)
export ROBOT_VERSION=62                               # 5W 轮臂版本
```

- 子模块版本由 `scripts/sdk_tools/sdk_version.env` 锁定，运行 `scripts/sdk_tools/install.sh` 安装。子模块单独成提交。来源见 `.gitmodules`：`drivers/leju/kuavo_humanoid_sdk`（gitcode，branch dev）、`LeTools-Learning`（github，branch main）。
- 测试前先 `source /opt/ros/noetic/setup.bash`，否则 `adapters/hardware/leju_wheeled/tests` 整个根 collection error。
- `infrastructure/ros_packages/` 用 `catkin build` 编译；其中 `build.sh` 是 `kuavo_tf2_web_republisher` 的专用编译脚本。
- 依赖见根目录 `requirements.txt`。

## 3. 怎么跑

主入口是 `apps/test_upper_init/run_behavior_tree_json.py`（场景无关，**必须显式传 `--scenario`**，没有默认场景）。

```bash
# 推荐入口（仓库根目录执行）
python3 apps/test_upper_init/run_behavior_tree_json.py --scenario orchestration/scenarios/<scene>
python3 apps/test_upper_init/run_behavior_tree_json.py --scenario orchestration/scenarios/<scene> --dry-run
python3 apps/test_upper_init/run_behavior_tree_json.py --scenario orchestration/scenarios/<scene> --dry-run --tick-once
python3 apps/test_upper_init/run_behavior_tree_json.py --scenario orchestration/scenarios/<scene> --spin
python3 apps/test_upper_init/run_behavior_tree_json.py --tree path/to/py_tree.json --board path/to/board.json
```

`--scenario` 自动取该目录下的 `py_tree.json` / `py_tree_child.json` / `board.json`；`--tree` / `--board` 优先级高于 `--scenario` 的默认取值。参数全表见 `apps/test_upper_init/readme.md`。

讲义场景 `orchestration/scenarios/instructional_case_*` 用 `--dry-run` 验证。目录名含 `real` 的场景不要默认执行。

退出码在 `main()` 末尾：`0`=成功，`1`=失败，`2`=其他/未达终态。

干跑模式：`STUDIO_DRY_RUN=1`（由 `--dry-run` 自动设置）。运动节点直接返回 SUCCESS 而不调用 IHardware，用于 CI / import 验证。

验证命令是 `pytest`，收集范围以 `pytest.ini` 的 `testpaths` 为准。该配置收不到 `skills/**/tests`、`adapters/hardware/leju_wheeled/mixins/tests`、`core/domain/tests`。别把既有报错当成自己改坏。

## 4. 架构

分层如下。新增类之前先读该目录里已有实现。

```
drivers/            底层硬件通信。kuavo_humanoid_sdk 是子模块
infrastructure/     ROS 包（kuavo_msgs、ocs2_msgs、相机驱动、YOLO 检测等）
core/               接口、数据模型、工具。只有 interfaces/、domain/、common/，没有 services/
config/             应用配置
adapters/           IHardware 实现
  hardware/factory.py
                    HardwareFactory.create_hardware，按 config['robot_type'] 选择
  hardware/leju_wheeled/
                    主力适配器 LejuWheeledArmHardware。mixin 以 hardware.py 的基类列表为准
  hardware/leju_wheeled/services/sdk_manager/
                    厂商 SDK 路径
  hardware/leju_wheeled/services/ros_manager/
                    不依赖厂商 SDK 的 ROS 直连路径
  hardware/leju_bipedal/
  hardware_ros2/    robot_type 为 leju_wheeled_ros2 或 ros2_wheeled
skills/             原子技能：manipulation/、state/、motion/、perception/、utility/
templates/          开发用技能模板
orchestration/      PyTrees 运行时。通用入口脚本在 apps/test_upper_init/run_behavior_tree_json.py
  engine/           BehaviorTreeFactory（JSON→树）、BehaviorTreeController（主循环 50Hz）
  nodes/            行为节点，由 BehaviorTreeFactory._build_node_index() 发现
  scenarios/        树 + 黑板 JSON
  shared_hardware.py    全局 IHardware 单例
  utils/blackboard_utils.py    将场景和子树参数写入进程内黑板
apps/               按测试层级组织的脚本。推荐的 SDK 接口测试在 test_kuavo_5w_sdk_adapter/
docs/               公开文档
tests/ scripts/
```

公开树里的 `CartonVisionMixin` 是 `adapters/hardware/leju_wheeled/mixins/__init__.py` 中的占位类，不要在公开树里补实现。

## 5. 关键模式

- **Result 模式**：`IHardware` 的动作类方法返回 `core.domain.result.Result`（success/message/data）；纯取值访问器按实际类型返回（如 `is_connected() -> bool`、`get_ee_poses() -> Optional[Dict]`）。用 `Result.ok()` / `Result.fail()`。预期内的失败走 Result。
- **硬件工厂**：`HardwareFactory.create_hardware(config)` 按 `config['robot_type']` 选择。支持 `leju_wheeled`、`leju_bipedal`、`mock`；`leju_wheeled_ros2` / `ros2_wheeled` 走 `adapters/hardware_ros2/`。
- **Mixin 组合**：新硬件能力在 `adapters/hardware/leju_wheeled/mixins/` 下新建 mixin，并加入 `LejuWheeledArmHardware` 的基类。基类名单以 `adapters/hardware/leju_wheeled/hardware.py` 为准。
- **行为树节点**：`scenarios/*/py_tree.json` → `BehaviorTreeFactory` 从 `orchestration/nodes/` 动态导入节点类；类名从 JSON 的 `name`/`nodeType`/`className` 字段解析，子树（`.json` 结尾）从 `py_tree_child.json` 加载。新增节点放 `orchestration/nodes/`，由 `_build_node_index()` 自动发现（snake_case 文件名 → PascalCase 类名）。
- **参数来源**（树 JSON 中）：`CUSTOM`（字面值）、`RESOLVED`（宏替换后的值）、`INPUT`（通过 `${var}` 从黑板读取）、`READ_BOARD`（显式黑板读取）。覆盖优先级：`override_params` > 黑板 > 默认值。
- **两条控制路径**：`services/sdk_manager/` 封装 Kuavo SDK（`ArmSDKManager` / `TimedCmdManager` / `LowLevelSDKManager` 继承 `BaseSDKManager`，细节见该目录 README.md）。`services/ros_manager/` 是 ROS 直连，不初始化厂商 SDK，类以该目录为准。控制模式枚举 `MPCControlMode` 在 `core/domain/enums.py`。
- **日志**：用 `core.common.logger.get_logger(__name__)`，支持 Trace ID 和相对路径。生产代码路径中不要用 `print()`。

## 6. 重要约定

- Core 层零外部依赖（不引入 ROS、SDK 等）。SDK 与状态管理都在 adapters 层。
- Adapters 层实现 IHardware；Apps 层消费 IHardware。应用代码中绝不直接导入适配器实现。
- 所有公共方法需要类型注解；动作类方法返回 `Result`，纯取值访问器按其实际类型标注。
- 轮式适配器的 ROS 话题/服务定义在 `kuavo_msgs` 中（通过 catkin 在 `infrastructure/ros_packages/` 编译）。

## 7. 文档在哪里

- `docs/` 是公开面，会同步上官网。章目以 `tests/test_docs_links.py` 的 `CHAPTER_ARTICLE_COUNTS` 和 `tests/test_docs_structure.py` 的 `CHAPTERS` 为准。调整章目时同步改这两处。
- 写含命令的讲义类文档时，遵守 `tests/test_docs_path_baseline.py` 的路径基准规则。

## 8. 收尾三查

下面三项只在交付任务结束时做。

1. `git status --porcelain -uall` 为空。
2. 未推送提交只落在本条交付分支上；分支名和 HEAD commit 写进交付说明，MR 从该分支开出。
3. 工作目录小于 5G；超了要写清是什么、何时删。
