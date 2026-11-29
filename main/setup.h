#pragma once
#include <stdbool.h>
#include "host/ble_gap.h"

/**
 * @brief 从 NVS 恢复已选择设备及其地址类型。
 * @param address 设备地址；加载目标时为输出缓冲区。
 * @param type 输出参数，接收保存的蓝牙地址类型。
 * @param has_type 输出参数，表示是否找到已保存的地址。
 */
void setup_load_target(uint8_t address[6], uint8_t *type, bool *has_type);
/**
 * @brief 查询设置模式是否已启动。
 * @return 设置模式已启动时返回 true。
 */
bool setup_active(void);
/**
 * @brief 查询已保存目标是否已被忘记。
 * @return 目标已被忘记时返回 true。
 */
bool setup_target_forgotten(void);
/**
 * @brief 查询是否正在取消配对。
 * @return 正在解绑时返回 true。
 */
bool setup_unpairing(void);
/**
 * @brief 启动设置热点、HTTP 服务及设备扫描。
 * @param own_addr_type 本机蓝牙地址类型。
 * @param scan_cb 处理扫描结果的 GAP 回调。
 */
void setup_start(uint8_t own_addr_type, ble_gap_event_fn *scan_cb);
/**
 * @brief 更新设置页面使用的蓝牙扫描列表。
 * @param disc 扫描到的蓝牙广播信息。
 */
void setup_record_device(const struct ble_gap_disc_desc *disc);
/**
 * @brief 从目标设备广播中提取显示名称。
 * @param disc 扫描到的蓝牙广播信息。
 */
void setup_record_target_name(const struct ble_gap_disc_desc *disc);
/**
 * @brief 记录当前连接设备并清除旧电量。
 * @param address 设备地址；加载目标时为输出缓冲区。
 */
void setup_set_connected(const ble_addr_t *address);
/**
 * @brief 更新连接设备名称并在需要时持久化。
 * @param name 设备名称字节。
 * @param len 数据长度，单位为字节。
 */
void setup_set_connected_name(const uint8_t *name, size_t len);
/**
 * @brief 保存当前连接设备的有效电量。
 * @param level 电量百分比，有效范围为 0 至 100。
 */
void setup_set_battery_level(uint8_t level);
/**
 * @brief 将当前设备标记为已配对并保存。
 */
void setup_mark_bonded(void);
/**
 * @brief 从蓝牙配对记录恢复目标设备状态。
 * @param address 设备地址；加载目标时为输出缓冲区。
 */
void setup_restore_bonded(const ble_addr_t *address);
/**
 * @brief 清除连接状态及当前电量。
 */
void setup_set_disconnected(void);
