# 给轮式机器人添加Adapter方法

以下路径以LeTools仓库根目录为基准。先读[Adapter模板](custom_adapter.py)和[硬件契约](../../core/interfaces/i_hardware.py)。本例的`get_torso_joint()`已经存在。只需读取腰部偏航时，在[Skill](../custom_skill/README.md)里选第四项即可，无需增加硬件方法。

## 确定放置位置

以ROS1轮式的[硬件目录](../../adapters/hardware/leju_wheeled/)为基准，按调用顺序查下面几处。表中列出源码仓的文件名。开源产物中的Adapter可能只有编译文件，开发时使用有对应源码的工程。

| 位置 | 查什么 | 何时修改 |
|---|---|---|
| `hardware.py`、`mixins/__init__.py` | 轮式硬件实际继承了哪些类，同名方法由谁提供 | 新增Mixin或改变组合时检查类导出、继承顺序和调用方的导入路径。 |
| `mixins/torso_mixin.py` | 已有方法如何调用Manager和转换单位 | 同类能力加到已有Mixin。头部参考`head_mixin.py`，手臂参考`arm_mixin.py`，定时命令参考`timedcmd_mixin.py`。 |
| `services/sdk_manager/low_level_sdk_manager.py` | SDK返回的数据、单位和失败条件 | 已有方法能提供所需数据时直接复用。需要接入ROS话题或服务时先查`services/ros_manager/`。 |
| `mixins/lifecycle_mixin.py` | Manager的创建、连接和关闭 | 新增资源时补齐初始化失败和退出时的清理。查询方法使用已初始化的Manager。 |

## 接入新能力

1. 回到仓库根目录，在`core/interfaces/`核对`IHardware`、`ICamera`、`IPerception`，按实际能力选择接口。先定义签名、单位、坐标系、数据顺序和失败条件。可选能力按现有约定在不支持的平台返回明确失败。新增抽象方法前检查各平台实现和测试替身。
2. 从模板取所需导入和方法体。替换方法名、Manager、参数校验及错误信息，保留底层失败消息和错误码。本例仅在Adapter把四个弧度值转成度，顺序为膝、腿、腰俯仰、腰偏航。读到缓存仅表示有数据。
3. 给已有Mixin增加方法无需登记新类。确需新建时，在`mixins/<功能>_mixin.py`定义`XxxMixin`，从`mixins/__init__.py`导出并加入`__all__`，在`hardware.py`导入并加入硬件类的基类列表。不要把`CustomAdapterMixin`直接挂到硬件类，也不要把新方法放入`mixins/legacy/`。
4. Skill通过注入的接口调用方法。若发布时会移除某个内部实现，单独验证公开环境能否加载。设备缺失或未启动时应能定位失败原因。

## 验证

在仓库根目录用模拟Manager返回腰部偏航角π/6弧度，检查Adapter是否返回30度。

```bash
python3 - <<'PY'
from math import isclose, pi
from types import SimpleNamespace
from core.domain.result import Result
from templates.custom_adapter.custom_adapter import CustomAdapterMixin

adapter = CustomAdapterMixin()
adapter._low_level_sdk_manager = SimpleNamespace(
    get_torso_joint=lambda: Result.ok(data=[0, 0, 0, pi / 6])
)
result = adapter.get_torso_joint()
assert result.success and isclose(result.data[3], 30.0)
print(result.data)
PY
```

在`tests/automated/adapters/`补生产方法测试。给Manager注入已知值，检查最终调用的方法、参数、返回值和失败传播。即使签名一致，也要验证硬件类实际调用了目标Mixin，避免落入接口的默认“不支持”实现。内部人工测试可参考`apps/test_internal/adapters/get_torso_joint.py`，由现场人员按设备条件执行。

[返回模板总览](../README.md)
