# LeTools开发与维护约定

适用于公开仓库和内部仓库。内部仓同时遵守`docs_internal/AGENTS.md`。路径和命令均从仓库根目录开始。新增能力先看[开发模板](templates/README.md)，维护已有功能先沿案例JSON、Node、Skill、Adapter查到实际调用方。

## 1. 开工前

- 先确认任务范围。用户要求检查或讨论时，只报告结果。只在授权范围内修改和暂存。未经用户明确授权，代理不得提交、推送、创建MR、执行合并、打标签或发布。提交授权不包含推送或合并授权。
- **禁止直接推送到上游仓库的`dev`、`master`等主线分支。** 所有主线改动通过MR合入。内部仓库的所有分支均禁止强制推送，包括`--force`、`--force-with-lease`和带`+`前缀的强制推送规则。
- 建分支前和推送前执行`git remote -v`，根据拉取和推送地址确认上游仓库及个人Fork。远程名称可自定义，不能凭`origin`、`upstream`或`fork`判断归属。推送前核对实际接收提交的仓库和远程目标分支。
- 执行`git rev-parse --show-toplevel`、`git branch --show-current`、`git rev-parse --short HEAD`和`git -c core.quotepath=false status -sb`。保留原有修改、未跟踪文件和子模块状态，禁止为清空工作区整仓还原。
- 并行任务使用独立的`git worktree`和分支，隔离ROS构建目录、端口和日志。同一分支只在一个工作区检出。临时验证用独立工作区或`git archive`，不要整仓复制。
- **代理不下发真机指令。** 关节角、位姿和速度由现场人员提供。先检查导入、初始化、复位和退出时的动作。默认执行离线测试和干跑，不自行启动roscore或执行真机、内部案例。仿真联调前确认独立的ROS Master、TF和设备连接。

## 2. 新增正式接口

一项新的机器人控制能力原则上配套一个Node、一个Skill和一个Adapter方法，三层使用同一功能名。先查同名实现，已有层直接复用。以`set_head_pose`为例。

| 层与模板 | 参考实现 | 新增位置与职责 |
|---|---|---|
| [Node](templates/custom_node/README.md) | [SetHeadPose](orchestration/nodes/set_head_pose.py) | `orchestration/nodes/<功能名>.py`。读黑板与输入，调用Skill，写回结果并报告节点状态。 |
| [Skill](templates/custom_skill/README.md) | [SetHeadPoseSkill](skills/motion/set_head_pose.py) | `skills/<领域>/<功能名>.py`。校验输入，组织调用和等待，处理超时及取消。 |
| [Adapter](templates/custom_adapter/README.md) | `set_head_pose()` | ROS1轮式在`adapters/hardware/leju_wheeled/mixins/`下选择对应的Mixin。本例见`adapters/hardware/leju_wheeled/mixins/head_mixin.py`。 |

当前开源仓库以`.pyc`形式提供`adapters/`下的业务模块，通过公共接口调用。查看或修改Adapter源码时，使用对应版本的内部仓库。

1. 确定输入、输出、单位、坐标系和成功条件。区分发令成功、请求受理和反馈到位。公开方法写类型注解。动作方法使用`Result.ok()`或`Result.fail()`，查询方法遵循原契约。
2. 查[公共契约](core/interfaces/)和各平台实现。通用数据放`core/domain/`，共用工具放`core/common/`。Core不引入ROS、厂商SDK或具体Adapter。新增抽象方法要核对现有实现和测试替身能否实例化。
3. 应用代码通过`adapters/hardware/factory.py`创建硬件，依赖`IHardware`，不直接导入具体适配器。核对`robot_type`，业务代码不从测试目录或模板导入。ROS2实现在`adapters/hardware_ros2/`。ROS1轮式按以下路径接入。
   - 在`adapters/hardware/leju_wheeled/mixins/__init__.py`核对Mixin导出，在`adapters/hardware/leju_wheeled/hardware.py`核对继承顺序。
   - SDK调用由`adapters/hardware/leju_wheeled/services/sdk_manager/`管理，ROS直连由`adapters/hardware/leju_wheeled/services/ros_manager/`管理。
   - 公共初始化、服务检查和复位复用`adapters/hardware/leju_wheeled/hardware_setup.py`。
4. Skill按职责放在`skills/motion/`、`skills/manipulation/`、`skills/state/`、`skills/perception/`或`skills/utility/`。组合已有方法时说明调用顺序和完成条件。正式接口与旧接口都需要的功能保留在公共模块。
5. 参照模板维护Node的`@define_manifest`、生命周期和参数。工厂递归扫描`orchestration/nodes/`下的Python文件，按文件名和转换后的类名建索引，如`orchestration/nodes/get_arm_ik_result.py`对应`GetArmIkResult`。跨子目录查重，普通动作无需手写注册表。纯流程节点放`orchestration/nodes/control/`，节点工具放`orchestration/nodes/utils/`。
6. 模板按需复制单个源码文件，替换类名、参数和导入。用生产路径测试成功、失败、非默认值、重入和中断。新代码不依赖旧路径别名。领域包的`__init__.py`保持轻量，避免批量导入导致循环依赖。

### 修改、迁移和删除已有功能

- 迁移目录、重命名或整理代码时，保持原有业务逻辑、接口参数、默认值和执行顺序不变。需要调整功能时，单独确认范围并另行提交。
- 修改公共接口的参数、默认值、单位、返回值或执行逻辑前，先查清所有调用方。用相同输入对照修改前后的返回值、黑板输出和预期动作，覆盖默认值和非默认值。若有不兼容变化，列出受影响的案例和迁移办法。
- 待替换的Node、Skill和ROS1轮式Mixin分别归入`orchestration/nodes/legacy/`、`skills/legacy/`和`adapters/hardware/leju_wheeled/mixins/legacy/`。轮式旧接口声明放在`core/interfaces/legacy/`。迁移前核对继承关系、动态导入、JSON类名、脚本、CI、说明和配套附件。保留共享功能，验证新旧输入输出后再切换调用方。
- 删除旧接口、案例或工具前，即使仓库内查不到调用，也要向维护者确认是否仍有人独立运行、现场使用或从仓库外调用。用途未确认时先保留，迁移时同步维护入口和导入路径。

## 3. 行为树与配置

新公开案例参照[场景模板](templates/custom_scenario/README.md)。在`orchestration/scenarios/<案例名>/`创建以下文件，使用小写下划线命名。操作说明写在`docs/`相应章节，沿用公共入口。

| 案例目录内的文件或子目录 | 用法 |
|---|---|
| `py_tree.json` | 主树组织阶段。将根节点`label`改为案例名。 |
| `py_tree_child.json` | 收录子树。`prepare.json`这样的名称是其中的键，动作的`name`填Node类名。 |
| `board.json` | 集中定义可调参数，用`READ_BOARD`等方式传给节点。检查重复键，布尔值用`true`或`false`。 |
| `hardware_config.json`（可选） | 只放案例需要覆盖的硬件设置。 |
| `orchestration/scenarios/<案例名>/配套源码/`（可选） | 集中存放经确认的附件、补丁和演示资源，注明版本、目录和依赖。 |

`orchestration/engine/`负责构树和执行，`orchestration/utils/`处理黑板等共用逻辑。场景的专用统计和反馈跟随案例维护。新案例不在根目录散放脚本、测试或Markdown。

### 开发和部署时使用config

按需从`config/`选择模板。例如首次部署时将`config/robot_config.yaml.template`复制为`config/robot_config.yaml`，保留已有配置。用`git check-ignore -v`确认忽略规则。新增字段要明确读取方、默认值、单位、优先级，用非默认值检查实际消费方收到的参数。

| 配置或启动文件 | 用途 |
|---|---|
| `config/app_config.yaml`、`config/robot_config.yaml.template` | 前者提供公共默认值。部署时在`config/robot_config.yaml`设置运行栈和轮式底盘品牌`chassis_brand`，嘉腾用`jaten`，玖物用`jibot`。场景不重复指定品牌。 |
| `config/leju_wheeled_ros2.json` | ROS2轮式硬件类型示例。选择的运行环境须与硬件类型一致。 |
| `config/end_effector_config.yaml.template` | 按实物配置`end_effector.type`，检查硬件配置是否另有覆盖。 |
| `config/camera_config.yaml.template`、`config/camera_orbbec.launch` | 配置相机、话题及帧率。启动前确认驱动由谁管理，避免重复启动。`config/camera_config_carton.yaml`供纸箱相机专项测试使用。 |
| `config/apriltag_config.yaml.template`、`config/apriltag_continuous.launch` | 核对标签族、ID和尺寸。连续检测路径按需拉起，使用`DetectTag`直接处理图像时无需额外启动连续检测。 |
| `config/vision_toolchain.yaml.template`、`config/kuavobrain_collection.yaml.template` | 分别配置6D视觉工具链和数据采集。按项目准备数据目录、相机、平台和凭据，本机配置不入库。 |
| `config/log_config.yaml` | `file_output`和`error_log_enabled`默认都开启。主日志包含错误，另存ERROR及以上日志。默认保留30天，`purge_days: 0`关闭过期清理。 |

`--scenario`选择案例目录。`--tree`、`--subtrees`、`--board`分别覆盖相应路径，`--hardware-config`替代场景硬件文件。`--config`显式指定运行配置，省略时仅在所选黑板顶层`runtime_config`为布尔值`true`时将该黑板作为运行配置。普通黑板参数仍由`--board`或案例目录提供。

入口统一用`core.common.logger.init_logging()`初始化，业务模块用`get_logger(__name__)`记录阶段、错误和Trace ID。生产代码使用日志接口，避免用`print()`记录运行状态。普通日志写入公共日志目录，默认`log/`。只有需要专用记录时才另写文件，放在对应案例下单独管理并排除出Git。

## 4. 测试和文档

| 内容 | 位置 |
|---|---|
| 公开自动化测试 | 分层测试放`tests/automated/adapters/`、`tests/automated/skills/`或`tests/automated/nodes/`。联调、案例、公共模块、文档和发布检查分别放`tests/automated/integration/`、`tests/automated/scenarios/`、`tests/automated/core/`、`tests/automated/docs/`和`tests/automated/release/`。专测待替换接口的用例放在`tests/automated/legacy/`下，按接口层或联调分类。 |
| 公开人工测试 | 分层脚本放`tests/manual/adapters/`、`tests/manual/skills/`或`tests/manual/nodes/`。联调脚本放`tests/manual/integration/`，共享辅助模块放`tests/manual/common/`。待替换的人工脚本放`tests/manual/legacy/`。缺少的目录按需创建。 |
| 人工测试转公开 | 从内部验证通过的`apps/test_internal/`直接迁到`tests/manual/`对应层。同步迁移必需的辅助模块、配置样例和说明，更新导入和命令，在没有内部目录的环境复测。 |
| 文档 | 公开用法写在`docs/`。改章目时同步[链接检查](tests/automated/docs/test_docs_links.py)和[结构检查](tests/automated/docs/test_docs_structure.py)，命令路径遵循[路径基准](tests/automated/docs/test_docs_path_baseline.py)。 |

Linux下先准备匹配的Python环境和依赖。ROS1项目按需编译`infrastructure/ros_packages/`并加载工作区。SDK版本参考`scripts/sdk_tools/sdk_version.env`，安装入口为`scripts/sdk_tools/install.sh`。子模块来源见`.gitmodules`。未经确认不得修改SDK和LeTools-Learning的仓库地址、跟踪分支或父仓锁定的提交。子模块版本变更单独提交。

```bash
source /opt/ros/noetic/setup.bash
source infrastructure/ros_packages/devel/setup.bash
export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
python3 -m pytest -q tests/automated/skills/test_custom_skill.py
python3 apps/test_upper_init/run_behavior_tree_json.py --scenario templates/custom_scenario --dry-run --tick-once
```

- `python3 -m pytest`按`pytest.ini`收集`tests/`和存在的`tests_internal/`。默认跳过各级名为`manual`或`standalone`的目录。专项自动化测试显式指定路径。人工脚本可能连接设备，由操作者核对后执行。
- 测试失败时先定位原因。不得为让检查通过而删除用例、增加跳过规则，或将用例移到默认不收集的目录。临时排查脚本默认不提交。
- 验证案例时，将示例中的`--scenario`指向实际修改的案例。公共入口用`--dry-run`检查加载。确认节点支持干跑后，才用`--dry-run --tick-once`执行一次更新。单独传`--tick-once`仍会进入正式启动流程。
- 首次返回`RUNNING`表示仍在执行。检查目标分支是否走到、黑板输入是否生效以及失败如何返回。真机动作另由现场验证。
- 涉及路径、案例或发布时，检查最终导入、附件内路径和开源过滤后的文件。公开代码及测试不能依赖内部仓库。编译与清理脚本只对独立产物目录运行。

## 5. 提交和交付

1. 从已确认的上游目标分支创建功能分支，按功能拆分提交。普通提交格式为`<type>(<scope>): <说明>`，范围可省。正文写清原因、涉及模块、行为变化和验证结果。按MR模板填写目的、风险、验证和回滚信息。
2. 只暂存本次目标路径。核对`git -c core.quotepath=false diff --cached --name-status -M`、`git diff --cached --check`和实际差异。检查LFS指针、附件内容及子模块状态。密钥、现场配置、日志、缓存和临时验证脚本不入库。
3. 将`base`设为本次MR的上游目标引用（`<上游远程名>/<目标分支>`）。推送前用`git log --oneline "$base..HEAD"`核对提交，用`git diff --check "$base...HEAD"`检查改动。使用Fork时，将功能分支推送到个人Fork，再向上游目标分支发起MR。未经授权不改写远端历史。
4. 报告分支、HEAD、实际执行结果、未覆盖项及未提交文件。提交后用`git status --porcelain -uall`确认剩余改动归属。工作区超过5GiB时说明占用和清理计划。
