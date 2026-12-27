# 新建并启动行为树案例

下面用`my_task`演示从复制模板到启动行为树的全过程。所有命令都在LeTools仓库根目录用Bash执行。首次使用先按[离线环境准备](../../docs/03-快速上手/01-不连接机器人.md)安装依赖。

**新案例无需注册，也不用另写启动脚本。** 给[公共启动入口](../../apps/test_upper_init/run_behavior_tree_json.py)传入`--scenario`和案例目录，程序会在该目录中查找主树、子树和黑板。先完成第1至3步，确认复制的场景能加载，再添加自己的动作。

## 1. 复制三份JSON

选择一个尚未使用的小写下划线名称。若使用其他名称，请替换下文所有的`my_task`。

```bash
dest=orchestration/scenarios/my_task
mkdir -- "$dest" && cp -- templates/custom_scenario/{py_tree,py_tree_child,board}.json "$dest/"
```

如果提示目录已存在，换一个名称再执行。创建成功后，打开新目录中的`py_tree.json`，将最外层`tree`的`"label": "custom_scenario"`改为`"label": "my_task"`，保留`"name": "Sequence"`。启动时用目录选择案例，日志用`label`显示根节点名称。

只复制JSON。本说明留在模板目录，案例操作说明放在`docs/05-案例示教/`，配套资源按需放在案例目录的`配套源码/`下。

## 2. 看懂主树如何找到动作

模板只有一个准备阶段，里面有一个等待动作。

```text
my_task（Sequence）
└── prepare.json（准备阶段）
    └── WaitSeconds（从黑板读取等待秒数）
```

| 模板文件 | 看哪里 | 本例如何执行 |
|---|---|---|
| [py_tree.json](py_tree.json) | `tree.childs` | 主树按顺序执行各阶段。第一项的`name`为`prepare.json`。 |
| [py_tree_child.json](py_tree_child.json) | 顶层键`prepare.json`下的`tree.childs` | 找到动作类`WaitSeconds`。它的参数`duration_sec`通过`READ_BOARD`读取`prepare_wait_sec`。 |
| [board.json](board.json) | `prepare_wait_sec` | 默认值为数字`0.5`，正式执行时等待0.5秒。要调整等待时长，只改这里。 |

`prepare.json`是子树集合里的键，无需创建第四个文件。模板的`Sequence`开启了记忆，某个动作返回`RUNNING`时，下一次从该动作继续。设置`memory`时使用JSON布尔值`true`或`false`，不要加引号。

## 3. 通过主入口离线检查

只检查能否加载时，执行以下命令。

```bash
python3 apps/test_upper_init/run_behavior_tree_json.py \
  --scenario orchestration/scenarios/my_task --dry-run
```

检查启动参数中的`tree`、`subtrees`、`board`是否都指向`my_task/`。按第1步改名后应显示子树数量`count=1`，根节点名为`my_task`。

再让行为树执行一次更新，查看首次状态。

```bash
python3 apps/test_upper_init/run_behavior_tree_json.py \
  --scenario orchestration/scenarios/my_task --dry-run --tick-once
```

保留原等待动作时会输出`[apps][dry-run] tick 后根状态: Status.SUCCESS`。[WaitSeconds](../../orchestration/nodes/control/wait_seconds.py)在干跑时跳过读参和计时。要验证等待时间是否来自黑板，可按[检查黑板传参](../README.md#检查黑板传参)操作，将示例中的`base`改为`"orchestration/scenarios/my_task/"`。若修改过默认时长，同时调整第一条断言的期望值。

## 4. 按需增加动作和阶段

- **复用已有节点**。在`py_tree_child.json`中找到`prepare.json`下的`tree.childs`，按执行顺序添加动作。动作的`name`填节点类名，`label`填便于排查的名称。例如同一个流程里两次等待都用`WaitSeconds`，可分别标为`wait_before_start`和`wait_after_check`。参数名和单位以节点的`@define_manifest`及实际读取代码为准。
- **新增节点**。按[Node模板](../custom_node/README.md)接入。工厂会扫描`orchestration/nodes/`，例如`read_torso_angle.py`对应`ReadTorsoAngle`。Node直接导入[Skill](../custom_skill/README.md)。需要新的硬件能力时再查[Adapter模板](../custom_adapter/README.md)。网页编辑器中的可选节点另行维护，命令行启动不依赖网页清单。
- **增加一个阶段**。例如要在准备后执行检查，先在子树集合中保留`prepare.json`，复制其内容作为同级键`check.json`的值，并调整新阶段的`label`和动作。再在主树的`tree.childs`末尾追加下方引用。只在子树集合中添加定义，主树不会执行它。

```json
{
  "name": "check.json",
  "label": "check",
  "params": {},
  "childs": [],
  "childBoard": []
}
```

修改后重新执行第3步。增加第二个阶段后，子树集合应显示`count=2`。这只表示读到了两份定义，还要核对主树引用顺序。新增节点先确认支持干跑，再加`--tick-once`。首次状态为`RUNNING`时，本轮还没结束，后续节点可能尚未执行。

## 5. 在配套环境中正式运行

**正式启动会初始化ROS和共享硬件，即使场景中只有等待节点。** 只想验证JSON时，完成第3步即可。单独使用`--tick-once`不会开启干跑。

1. 按[仿真环境安装](../../docs/02-环境安装/01-仿真环境.md)准备SDK和ROS消息。以ROS 1轮式仿真为例，按[仿真启动说明](../../docs/03-快速上手/02-仿真中运行一个动作.md)启动控制器和TF转发服务，保持两个终端运行。第三个终端使用下方命令启动自己的案例。
2. 核对`ROS_MASTER_URI`和控制器节点，确认连接的是本次仿真。需要相机、夹爪或推理服务的案例，先按各自说明准备这些依赖。真机部署另见[真机环境安装](../../docs/02-环境安装/02-真机环境.md)。
3. 场景需要覆盖默认硬件设置时，才在案例目录增加`hardware_config.json`。显式传入`--hardware-config`时优先使用指定文件。轮式底盘品牌请核对[机器人配置模板](../../config/robot_config.yaml.template)中的`chassis_brand`。

```bash
source /opt/ros/noetic/setup.bash
source infrastructure/ros_packages/devel/setup.bash
python3 apps/test_upper_init/run_behavior_tree_json.py \
  --scenario orchestration/scenarios/my_task
```

看到`[BehaviorTree] 完成: SUCCESS`表示整棵树执行成功。加入运动动作后，按案例要求核对位置、姿态或传感器反馈。若输出`FAILURE`，先查失败节点名称和反馈信息。

## 常见问题

| 现象 | 优先检查 |
|---|---|
| 提示主树不存在，或加载了别的案例 | `--scenario`填目录路径。单独指定的`--tree`、`--subtrees`、`--board`会分别覆盖默认路径。 |
| 找不到`prepare.json`或`check.json` | 对照主树的`name`与子树集合的顶层键，检查大小写和`.json`后缀。 |
| 找不到动作类或导入失败 | 检查文件名、类名、依赖模块及其他目录中的同名文件。新节点用公共入口重新加载。 |
| 改了黑板参数但动作没变 | 检查`READ_BOARD`的`board_key`与黑板键是否一致，查找缺键告警。使用`CUSTOM`的参数会读取固定值。 |
| 干跑通过，正式启动提示硬件预热失败 | 查看首条初始化错误，核对ROS连接、生成的消息包、SDK和实际加载的硬件配置。 |

[返回模板总览](../README.md)
