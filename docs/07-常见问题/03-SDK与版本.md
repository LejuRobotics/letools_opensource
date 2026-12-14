# SDK与版本

本页区分“仓库计划安装的版本”“子模块检出的版本”和“Python实际导入的版本”。三者不能互相代替。以下为脚本与源码核对，兼容组合、仿真及硬件均未在本轮实测。

## 更新后出错，不知道实际用了哪个SDK

先保存当前状态，不执行更新、卸载或`git submodule update --remote`：

```bash
cd ~/letools_opensource
source /opt/ros/noetic/setup.bash
source infrastructure/ros_packages/devel/setup.bash
git describe --tags --always --dirty
grep -n '^SDK_REPO_' scripts/sdk_tools/sdk_version.env
if test -f scripts/sdk_tools/sdk_config.sh; then
  grep -n 'SDK_REPO_\|SDK_ROS_DEVEL_PATH\|SDK_VERSION_STRATEGY' \
    scripts/sdk_tools/sdk_config.sh
fi
git submodule status drivers/leju/kuavo_humanoid_sdk
python3 -m pip show kuavo-humanoid-sdk
python3 -c 'import kuavo_humanoid_sdk; print(kuavo_humanoid_sdk.__file__)'
```

[`scripts/sdk_tools/sdk_version.env`](../../scripts/sdk_tools/sdk_version.env) 记录当前仓库验证过的 SDK 分支和 tag。部署前还需确认机型和控制器版本的配套要求。

安装脚本还允许本地`sdk_config.sh` **同时设置** `SDK_REPO_BRANCH`和`SDK_REPO_TAG`来覆盖基线。只设置一项不会构成有效覆盖。反馈时应保留脚本打印的最终目标，而非只报锁定文件。

**处理与验证**：确认是否有经过批准的本地覆盖、实际导入是否来自预期解释器。修复后重新执行上面的查询，确保目标tag、子模块commit、包元数据与模块路径可解释；再验证原失败功能。

## `.gitmodules`分支和锁定分支不同，需要手动统一吗？

不需要为了文字一致而改分支名。`.gitmodules`的branch用于`git submodule update --remote`的跟踪目标；普通子模块更新使用父仓库记录的gitlink，安装脚本则选择锁定文件或显式本地覆盖的tag。

子模块已初始化时可只读检查：

```bash
cd ~/letools_opensource
git config -f .gitmodules --get submodule.drivers/leju/kuavo_humanoid_sdk.branch
git -C drivers/leju/kuavo_humanoid_sdk status --short
git -C drivers/leju/kuavo_humanoid_sdk rev-parse HEAD
git -C drivers/leju/kuavo_humanoid_sdk describe --tags --exact-match
```

没有精确tag时，保留commit与命令错误，不把分支名当成版本号。需要回到批准版本时，先保存本地修改并按安装页处理；不要用强制检出覆盖修改。

**验证**：检出的commit对应批准tag，安装目标与实际导入一致。`master`的最新HEAD不能冒充固定tag。

## 子模块下载超时，安装脚本中途退出

**现象**：`unable to access ... timed out`、拉取tag失败，或SDK目录为空。先做不联网的定位：

```bash
cd ~/letools_opensource
git config -f .gitmodules --get submodule.drivers/leju/kuavo_humanoid_sdk.url
git submodule status drivers/leju/kuavo_humanoid_sdk
command -v git
command -v python3
```

核对URL与现场网络 / 代理配置，交由网络或仓库维护者处理访问问题。不要换成不明镜像源，也不要删除`.git/modules`来“修复网络”。

恢复网络后，按[仿真环境](../02-环境安装/01-仿真环境.md)或[真机环境](../02-环境安装/02-真机环境.md)重新执行安装流程，前提是已经备份子模块修改并确认目标版本。安装脚本会联网、调整子模块及Python安装，不是诊断命令。

**验证**：安装完整结束，SDK源码与消息包存在，随后在运行LeTools的Python中完成导入验证。安装退出码为零不证明控制器接口兼容。

## `pip show`有SDK，`import`仍失败

```bash
cd ~/letools_opensource
source /opt/ros/noetic/setup.bash
source infrastructure/ros_packages/devel/setup.bash
command -v python3
python3 -m pip --version
python3 -c 'import sys; print(sys.executable); print(sys.path)'
# ROS1：先按安装页加载 Noetic 与本项目 devel，再做以下检查
python3 -c 'import kuavo_msgs, ocs2_msgs; print("消息包可导入")'
python3 -c 'from kuavo_humanoid_sdk import KuavoRobot; print("SDK Ready")'
```

- pip与Python不同环境：改用预期解释器，不向多个环境反复安装。
- 缺消息包：核对已编译的devel与本地`SDK_ROS_DEVEL_PATH`；SDK包装脚本会检查消息目录，但仍需运行终端正确加载环境。
- 缺`kuavo_common` / `robot_version`：按[安装与环境](01-安装与环境.md)检查源码和Python路径。

**验证**：原异常消失，模块路径指向预期安装。只做import不实例化`KuavoRobot`，也不将`SDK Ready`当作机器人连接测试。

## SDK对齐了，控制器或特殊机型仍失败

**现象**：缺服务、模式拒绝，或某功能只在另一机型上工作。除LeTools / SDK外，还要核对实际运行的运控提交、镜像身份、`ROBOT_VERSION`和启动方式。

在Docker宿主机检查已有镜像、容器；不要用镜像名字推断镜像内容：

```bash
cd ~/letools_opensource
docker image ls --digests
docker ps -a --format 'table {{.Names}}\t{{.Image}}\t{{.Status}}'
printf 'ROBOT_VERSION=%s\n' "${ROBOT_VERSION:-}"
```

运控commit应在实际源码目录查询，而不是对LeTools仓库执行git后当作运控版本。V63、特殊底盘或其他硬件是否需要专用分支，应由维护者根据型号和缺失接口确认，不自行切beta分支到真机。

**验证**：批准的版本组合中，所需服务与消息契约存在，原故障在对应环境不再出现，并完成实际反馈验证。完整采集项见[其他问题与反馈](07-其他问题与反馈.md)。
