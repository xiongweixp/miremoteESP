#pragma once
#include <stdbool.h>
#include "host/ble_gap.h"

void setup_load_target(uint8_t address[6], uint8_t *type, bool *has_type);
bool setup_active(void);
bool setup_target_forgotten(void);
bool setup_unpairing(void);
void setup_start(uint8_t own_addr_type, ble_gap_event_fn *scan_cb);
void setup_record_device(const struct ble_gap_disc_desc *disc);
void setup_record_target_name(const struct ble_gap_disc_desc *disc);
void setup_set_connected(const ble_addr_t *address);
void setup_set_connected_name(const uint8_t *name, size_t len);
void setup_set_battery_level(uint8_t level);
void setup_mark_bonded(void);
void setup_restore_bonded(const ble_addr_t *address);
void setup_set_disconnected(void);
