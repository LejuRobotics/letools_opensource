# 行为树 JSON 启动器使用说明

> 本文中的相对路径（如 `apps/test_upper_init/run_behavior_tree_json.py`、
> `orchestration/scenarios/`）一律相对 **LeTools 仓库根目录**；各命令需在仓库根目录下执行。

## 简介

轻量级机器人行为树启动工具，仅负责从 JSON 加载并运行行为树，**所有业务逻辑由行为树配置定义**。支持离线验证（无 ROS）和 ROS 环境运行。

> 启动器没有默认场景。推荐用 `--scenario` 指定场景目录。[一次场景运行经过哪些组件](../../docs/06-进阶开发/01-系统架构与分层.md#一次场景运行经过哪些组件)

<!-- AUTO-GENERATED:START directory-tree -->
## 目录结构

```
apps/test_upper_init/
├── readme.md                           # 本文件
└── run_behavior_tree_json.py            # 通用 JSON 行为树启动器（场景无关）
```

| 脚本 | 用途 | 适用场景 |
|------|------|----------|
| `run_behavior_tree_json.py` | 通过`--scenario`或`--tree`加载一棵行为树并运行 | 通用入口 / CI / 多场景复用 |

<!-- AUTO-GENERATED:END directory-tree -->
---

## 选择场景文件

| 使用场景 | 参数 |
|---|---|
| 运行完整案例 | 用 `--scenario DIR` 读取目录下的主树、子树集合、黑板和可选的硬件配置。 |
| 临时换一份配置 | 保留 `--scenario DIR`，加上 `--board PATH` 等参数覆盖对应文件。 |
| 单独加载主树 | 用 `--tree PATH` 指定主树，按需传入 `--subtrees PATH` 和 `--board PATH`。 |

---

## 快速使用

### 1. 前置要求

- Python 3.8+
- 运行真实机器人需 ROS 环境(`source infrastructure/ros_packages/devel/setup.bash`)
- 项目根目录执行

### 2. 基本命令

```bash
# 指定场景运行(最常用)
python3 apps/test_upper_init/run_behavior_tree_json.py \
  --scenario orchestration/scenarios/<your_scenario>

# 干跑验证(无 ROS、不连硬件)
python3 apps/test_upper_init/run_behavior_tree_json.py \
  --scenario orchestration/scenarios/<your_scenario> --dry-run

# 干跑 + 单次 tick
python3 apps/test_upper_init/run_behavior_tree_json.py \
  --scenario orchestration/scenarios/<your_scenario> --dry-run --tick-once

```

---

## 核心参数

<!-- AUTO-GENERATED:START script-reference -->
### `run_behavior_tree_json.py` — 通用入口

| 参数 | 必填 | 说明 | 示例 |
|------|:----:|------|------|
| `--scenario DIR` | 否 | 场景文件夹，自动从该目录取 `py_tree.json` / `py_tree_child.json` / `board.json`（未指定场景时需用 `--tree` 提供主树） | `--scenario orchestration/scenarios/instructional_case_01` |
| `--tree PATH` | 否 | 显式指定主树路径（优先级高于 `--scenario` 默认值） | `--tree path/to/py_tree.json` |
| `--subtrees PATH` | 否 | 显式指定子树集合文件（单文件 `py_tree_child.json`） | `--subtrees path/to/child.json` |
| `--board PATH` | 否 | 显式指定黑板 JSON | `--board path/to/board.json` |
| `--dry-run` | 否 | 离线验证：不初始化 ROS，不连硬件；需 `py_trees` 可用 | `--dry-run` |
| `--tick-once` | 否 | 与 `--dry-run` 合用：执行一次 tick | `--dry-run --tick-once` |
| `--spin` | 否 | 树跑完后 `rospy.spin()`（Ctrl+C 退出） | `--spin` |
| `--parallel-load` | 否 | 启用并行构树（可能引发 import 死锁，默认关闭） | `--parallel-load` |
| `--ros-node NAME` | 否 | ROS 节点名，默认 `behavior_tree_main` | `--ros-node behavior_tree_main` |

## 场景目录规范

```
your_scenario/
├── py_tree.json            # 必需 - 主树
├── py_tree_child.json      # 必需 - 子树集合(单文件,key 为子树文件名)
└── board.json              # 必需 - 黑板
```

`py_tree_child.json` 是**唯一**受支持的子树加载机制:文件是 dict,key 是子树文件名(如 `demo_walk.json`),value 是子树完整 JSON(含 `tree` / `interface` 字段)。`py_tree.json` 节点中通过 `"name": "demo_walk.json"` 引用,**`name` 必须与 `py_tree_child.json` 的 key 完全一致**。

`BehaviorTreeFactory` 在 `subtree_config` dict 中按 key 查找子树,找不到时直接 `KeyError` 退出(不会"宽松"地从同目录 glob)。

```
your_scenario/
├── py_tree.json                            # 主树，内嵌引用若干 demo_*.json
├── board.json
├── demo_single_tag_walk_and_pick.json      # 子树 1
├── demo_single_tag_lift.json               # 子树 2
└── demo_single_tag_back_and_reset.json     # 子树 3
```

适用场景：案例可拆成 3+ 棵独立子树，且各自有 README/测试价值时。

---

## 三链运行模式

每个场景都应在以下三链上验证：

### 链 1：干跑(无 ROS、无硬件)

```bash
python3 apps/test_upper_init/run_behavior_tree_json.py \
  --scenario <DIR> --dry-run --tick-once
```

- 节点走桩逻辑(读 `STUDIO_DRY_RUN=1`)
- 验证：import、JSON 解析、节点索引、初始 tick 不出 FAILURE
- 退出码 0 = 通过；1 = FAILURE 出现

### 链 2：MuJoCo 仿真

需先**手动**启动 MuJoCo 仿真器(在 `kuavo-ros-opensource` 仓库)，然后：

```bash
python3 apps/test_upper_init/run_behavior_tree_json.py --scenario <DIR>
```
- 关联文件夹如下（目录下有相应readme）
```
orchestration
├──orchestration/engine          
├──orchestration/nodes    
└──orchestration/scenarios            
```
```
skills 
└── skills/<domain>/
```


- 节点调用 `IHardware` 桩
- 验证：节点时序、blackboard 流转、`/robot_tag_info` 等话题可读

### 链 3：真机 + 兜底

需先启动下位机控制器(`load_kuavo_real.launch`)，然后同上条命令。

- 节点调用真实硬件
- 验证：闭环控制、超时处理(`real_tag_timeout_sec` 内未识别到真实 Tag 时返回 FAILURE；仅在显式 `fallback_to_virtual=true` 时注入 fake tag，真机不要开启)

---

## 退出码

| 运行方式 | 退出码与结果 |
|---|---|
| 仅`--dry-run` | 加载成功返回0。没有执行tick，加载失败返回非零。 |
| `--dry-run --tick-once` | 根状态为`SUCCESS`或`RUNNING`时返回0，`FAILURE`或其他状态返回1。查看`tick 后根状态`可区分已完成与仍在运行。 |
| 正式执行且未使用`--spin` | 根节点终态`SUCCESS`返回0，`FAILURE`返回1，其他状态返回2。 |

正式执行时，`--spin`在树结束后保持ROS进程运行。核对任务结果时查看根节点终态。

---

## 排错清单

| 现象 | 可能原因 | 建议 |
|---|---|---|
| `[apps] 主树 py_tree.json 不存在` | `--scenario` 路径错或漏参数 | 检查 cwd 和参数 |
| `[apps] 子树集合文件不存在，忽略` | `--subtrees` 指向错误路径 | 该警告通常可忽略，除非预期有子树 |
| 节点 FAILURE: `KeyError` on blackboard | 节点未声明 READ access | 查 `orchestration/nodes/node_*.py` 的 `__init__` 中 `register_key` |
| `dry-run` 通过但真机 FAILURE | 干跑不调 `IHardware` | 看节点 `feedback_message`，可能硬件未连接 |
| `board.json missing key: X` | 新增 input 但 board 未同步 | 同步更新 `board.json` 字段 |
| 节点一直 RUNNING 不退出 | 等待某 blackboard key 永不到达 | 检 `NodeWaitForBlackboard` 超时配置或上游节点是否写入 |

---

## 简单说明

- 若需单独指定主树/子树/黑板文件,可使用 `--tree` / `--subtrees` / `--board` 参数,优先级高于 `--scenario`
- `board.json` 支持两种结构:扁平 dict 或分组 list(启动器自动识别)
- 子树 JSON 的 `interface.inputs` 字段描述该子树需要的外部输入
- 节点类自动从 `orchestration/nodes/` 发现:snake_case 文件名 → PascalCase 类名
- 编排和节点扩展见[各层扩展指南](../../docs/06-进阶开发/02-各层扩展指南.md)
- 完整链路示例见各 scenario 自带 readme(如 [instructional_case_05](../../orchestration/scenarios/instructional_case_05/README.md))

---


## 简单说明
