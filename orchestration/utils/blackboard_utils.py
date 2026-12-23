import os
import json
import py_trees
from typing import Dict, Any, List


def _convert_board_value(raw_value: Any, val_type: str) -> Any:
    """按黑板字段类型转换，未指定转换规则时保留传入值。"""
    if val_type == "int":
        return int(raw_value)
    if val_type == "float":
        return float(raw_value)
    if val_type == "bool":
        return str(raw_value).lower() in ("true", "1", "yes")
    if val_type == "intArr":
        return [int(x.strip()) for x in str(raw_value).split(',')]
    if val_type == "floatArr":
        return [float(x.strip()) for x in str(raw_value).split(',')]
    return raw_value


def apply_flat_board_json(
    blackboard_client: py_trees.blackboard.Client,
    json_file_path: str,
) -> None:
    """
    加载扁平 dict 格式的 board.json。
    顶层键直接写入黑板，值为 dict/list 等原生类型。
    """
    if not os.path.exists(json_file_path):
        print(f"警告: JSON文件不存在: {json_file_path}")
        return

    with open(json_file_path, "r", encoding="utf-8") as f:
        data = json.load(f)

    if not isinstance(data, dict):
        print(f"警告: 扁平 board 格式应为 dict: {json_file_path}")
        return

    for key, value in data.items():
        if isinstance(value, list) and value and isinstance(value[0], dict) and "key" in value[0]:
            continue
        try:
            blackboard_client.register_key(key=key, access=py_trees.common.Access.WRITE)
        except Exception:
            pass
        try:
            blackboard_client.set(key, value)
        except Exception as e:
            print(f"设置黑板键 {key} 失败: {e}")


def apply_blackboard_data_from_json(blackboard_client: py_trees.blackboard.Client, json_file_path: str, use_group_prefix: bool = False) -> None:
    """
    从JSON文件加载键值对，并应用到blackboard客户端
    支持将分组和键解析为"group.key"格式，例如 common.box_length

    Args:新版本更新： 增加 use_group_prefix 参数，适配新版本 board.json 的键名格式
    """
    if not os.path.exists(json_file_path):
        print(f"警告: JSON文件不存在: {json_file_path}")
        return

    with open(json_file_path, 'r', encoding='utf-8') as f:
        data = json.load(f)

    # 预先收集所有需要注册的键
    all_keys = []
    if isinstance(data, dict):
        for group_name, group_items in data.items():
            if isinstance(group_items, list):
                for kv_item in group_items:
                    if isinstance(kv_item, dict) and 'key' in kv_item and 'value' in kv_item:
                        full_key = f"{group_name}_{kv_item['key']}" if use_group_prefix else kv_item['key']
                        all_keys.append(full_key)

    # 批量注册所有键的写入权限
    for key in all_keys:
        try:
            # 使用不带前导斜杠的键名
            blackboard_client.register_key(key=key, access=py_trees.common.Access.WRITE)
        except Exception as e:
            print(f"注册键 {key} 的写入权限失败: {e}")

    # 现在设置所有键值对
    if isinstance(data, dict):
        # 遍历每个分组（如common、head等）
        for group_name, group_items in data.items():
            if isinstance(group_items, list):
                # 处理分组内的每个key-value对象
                for kv_item in group_items:
                    if isinstance(kv_item, dict) and 'key' in kv_item and 'value' in kv_item:
                        # 构建完整的键名：use_group_prefix=True 时 group_key，否则直接用 key
                        full_key = f"{group_name}_{kv_item['key']}" if use_group_prefix else kv_item['key']
                        
                        # 解析 value 以及可选的 type 字段
                        raw_value = kv_item['value']
                        val_type = kv_item.get('type', 'str')  # 如果没提供type，默认当字符串处理
                        try:
                            value = _convert_board_value(raw_value, val_type)
                        except Exception as e:
                            print(f"转换键 {full_key} (type: {val_type}) 的值 {raw_value} 失败: {e}")
                            value = raw_value  # 若转换失败则保留原有字符
                            
                        print(f"设置黑板键 {full_key} 为 {value} (type: {val_type})")

                        # 处理嵌套键路径（如pick_pose.stand_position_in_tag）
                        if '.' in kv_item['key']:
                            _apply_nested_dict_to_blackboard(blackboard_client, full_key, value)
                        else:
                            # 设置简单的键值对
                            try:
                                blackboard_client.set(full_key, value)
                            except Exception as e:
                                print(f"设置黑板键 {full_key} 失败: {e}")


def apply_board_params_to_blackboard(blackboard_client: py_trees.blackboard.Client, board_params: List[Dict], namespace: str = "", use_key_prefix: bool = True) -> None:
    """
    将子树 board 参数数组注册并设置到黑板。
    当子树配置中有 board 字段时调用。
    - use_key_prefix=True（写入全局黑板）: full_key = f'{namespace}_{key}'，例如 grasp_box_subtree_ForceRatioZ
    - use_key_prefix=False（写入子树独立黑板）: full_key 为 param 的 key，例如 ForceRatioZ
    参数格式参考 board.json 中的单条参数（key, remark, type, value, ...）。
    """
    if not board_params or not isinstance(board_params, list):
        return
    for kv_item in board_params:
        if not isinstance(kv_item, dict) or 'key' not in kv_item or 'value' not in kv_item:
            continue
        full_key = f"{namespace}_{kv_item['key']}" if use_key_prefix and namespace else kv_item['key']
        raw_value = kv_item['value']
        val_type = kv_item.get('type', 'str')
        try:
            value = _convert_board_value(str(raw_value), val_type)
        except Exception as e:
            print(f"转换键 {full_key} (type: {val_type}) 的值 {raw_value} 失败: {e}")
            value = raw_value
        try:
            blackboard_client.register_key(key=full_key, access=py_trees.common.Access.WRITE)
            blackboard_client.set(full_key, value)
        except Exception as e:
            print(f"注册/设置黑板键 {full_key} 失败: {e}")


def _apply_nested_dict_to_blackboard(blackboard_client: py_trees.blackboard.Client, prefix: str, data: Any) -> None:
    """
    递归地将嵌套字典应用到黑板上
    """
    if isinstance(data, dict):
        for key, value in data.items():
            # 构建嵌套键路径
            nested_key = f"{prefix}.{key}"
            _apply_nested_dict_to_blackboard(blackboard_client, nested_key, value)
    else:
        # 设置最终的键值对
        try:
            # 尝试注册键（如果尚未注册）
            try:
                blackboard_client.register_key(key=prefix, access=py_trees.common.Access.WRITE)
            except:
                pass  # 如果已经注册过，忽略错误

            blackboard_client.set(prefix, data)
        except Exception as e:
            print(f"设置嵌套黑板键 {prefix} 失败: {e}")
