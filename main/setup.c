#include "setup.h"
#include <stdio.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "host/ble_hs_adv.h"
#include "host/ble_hs.h"
#include "cJSON.h"

#define MAX_DEVICES 40
static const char *TAG = "setup";
/* 蓝牙回调与 HTTP 处理任务共享设备状态，通过临界区保护快照。 */
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
/* 设置模式、目标已忘记和解绑进行中的状态供不同任务读取。 */
static atomic_bool active;
static atomic_bool forgotten;
static atomic_bool unpairing;
static uint8_t scan_address_type;
static ble_gap_event_fn *setup_scan_callback;
/* 扫描列表按地址和地址类型去重；last_seen 用于满表时淘汰旧设备。 */
static struct device { ble_addr_t addr; char name[32]; int rssi; } devices[MAX_DEVICES];
static TickType_t last_seen[MAX_DEVICES];
static unsigned count;
/* 当前连接、已保存的目标和广播名称分别维护，避免断线后丢失配对信息。 */
static struct device connected_device;
static bool connected;
/* -1 表示尚未读取到有效电量；电量不跨连接保存。 */
static int battery_level = -1;
static char target_name[32];
static struct device saved_device;
static bool saved, bonded;
/* 用户自定义名称优先于遥控器广播或设备信息中的名称。 */
static bool custom_name;

/**
 * @brief 校验并复制 UTF-8 名称，确保按字符边界截断。
 * @param dest 接收名称的目标缓冲区。
 * @param capacity 目标缓冲区容量，单位为字节。
 * @param source 输入的名称字节。
 * @param length 输入名称长度，单位为字节。
 * @return 输入 UTF-8 有效时返回 true，否则返回 false。
 */
static bool copy_utf8_name(char *dest, size_t capacity, const uint8_t *source, size_t length)
{
    /* 按完整 UTF-8 字符复制，避免截断多字节字符；非法字节用问号替换。 */
    size_t in = 0, out = 0;
    bool complete = true;
    while (in < length && source[in]) {
        uint8_t c = source[in];
        size_t n = c < 0x80 ? 1 : (c >= 0xc2 && c <= 0xdf ? 2 :
                   (c >= 0xe0 && c <= 0xef ? 3 : (c >= 0xf0 && c <= 0xf4 ? 4 : 0)));
        if (!n || in + n > length) {
            complete = false;
            if (out + 1 >= capacity) break;
            dest[out++] = '?';
            ++in;
            continue;
        }
        bool valid = true;
        for (size_t j = 1; j < n; ++j)
            if ((source[in + j] & 0xc0) != 0x80) valid = false;
        if (n >= 3 && ((c == 0xe0 && source[in + 1] < 0xa0) ||
                       (c == 0xed && source[in + 1] >= 0xa0) ||
                       (c == 0xf0 && source[in + 1] < 0x90) ||
                       (c == 0xf4 && source[in + 1] >= 0x90))) valid = false;
        if (!valid) {
            complete = false;
            if (out + 1 >= capacity) break;
            dest[out++] = '?';
            ++in;
            continue;
        }
        if (out + n >= capacity) break;
        memcpy(dest + out, source + in, n);
        in += n; out += n;
    }
    if (capacity) dest[out] = 0;
    return complete;
}

/**
 * @brief 将设备地址、名称和配对状态保存到 NVS。
 * @param device 设备信息。
 * @param is_bonded 是否已经完成蓝牙配对。
 */
static void save_device(const struct device *device, bool is_bonded)
{
    /* 地址和地址类型一起持久化，重启后用于重新扫描和连接。 */
    uint8_t address[7];
    memcpy(address, device->addr.val, 6); address[6] = device->addr.type;
    nvs_handle_t nvs;
    if (nvs_open("remote", NVS_READWRITE, &nvs) != ESP_OK) return;
    esp_err_t rc = nvs_set_blob(nvs, "address", address, sizeof(address));
    if (rc == ESP_OK) rc = nvs_set_str(nvs, "name", device->name);
    if (rc == ESP_OK) rc = nvs_set_u8(nvs, "bonded", is_bonded);
    if (rc == ESP_OK) rc = nvs_commit(nvs);
    if (rc != ESP_OK) ESP_LOGW(TAG, "Could not save device details: %s", esp_err_to_name(rc));
    nvs_close(nvs);
}

/**
 * @brief 从目标设备广播中提取显示名称。
 * @param disc 扫描到的蓝牙广播信息。
 */
void setup_record_target_name(const struct ble_gap_disc_desc *disc)
{
    struct ble_hs_adv_fields fields;
    target_name[0] = 0;
    if (ble_hs_adv_parse_fields(&fields, disc->data, disc->length_data) == 0 && fields.name) {
        ESP_LOGI(TAG, "Remote advertising name bytes, length=%u", fields.name_len);
        ESP_LOG_BUFFER_HEX(TAG, fields.name, fields.name_len);
        copy_utf8_name(target_name, sizeof(target_name), fields.name, fields.name_len);
    }
}

/**
 * @brief 记录当前连接设备并清除旧电量。
 * @param address 设备地址；加载目标时为输出缓冲区。
 */
void setup_set_connected(const ble_addr_t *address)
{
    portENTER_CRITICAL(&lock);
    connected_device.addr = *address;
    memcpy(connected_device.name, target_name, sizeof(target_name));
    if ((custom_name || !connected_device.name[0]) && saved && memcmp(saved_device.addr.val, address->val, 6) == 0)
        memcpy(connected_device.name, saved_device.name, sizeof(connected_device.name));
    connected = true;
    battery_level = -1;
    portEXIT_CRITICAL(&lock);
}

/**
 * @brief 更新连接设备名称并在需要时持久化。
 * @param name 设备名称字节。
 * @param len 数据长度，单位为字节。
 */
void setup_set_connected_name(const uint8_t *name, size_t len)
{
    if (!len || forgotten) return;
    char clean[sizeof(connected_device.name)] = {0};
    if (!copy_utf8_name(clean, sizeof(clean), name, len)) {
        ESP_LOGW(TAG, "Ignoring invalid UTF-8 device name");
        return;
    }
    struct device snapshot; bool persist = false, is_bonded = false;
    portENTER_CRITICAL(&lock);
    if (connected) {
        if (!custom_name) memcpy(connected_device.name, clean, sizeof(clean));
        if (saved && memcmp(saved_device.addr.val, connected_device.addr.val, 6) == 0 &&
            strcmp(saved_device.name, connected_device.name) != 0) {
            memcpy(saved_device.name, connected_device.name, sizeof(saved_device.name));
            snapshot = saved_device; persist = true; is_bonded = bonded;
        }
    }
    portEXIT_CRITICAL(&lock);
    /* 临界区内只复制快照，较慢的 NVS 写入放到锁外。 */
    if (persist) save_device(&snapshot, is_bonded);
}

/**
 * @brief 将当前设备标记为已配对并保存。
 */
void setup_mark_bonded(void)
{
    if (forgotten) return;
    struct device snapshot; bool persist = false;
    portENTER_CRITICAL(&lock);
    if (connected) {
        saved_device = connected_device; saved = bonded = true;
        snapshot = saved_device; persist = true;
    }
    portEXIT_CRITICAL(&lock);
    if (persist) save_device(&snapshot, true);
}

/**
 * @brief 从蓝牙配对记录恢复目标设备状态。
 * @param address 设备地址；加载目标时为输出缓冲区。
 */
void setup_restore_bonded(const ble_addr_t *address)
{
    portENTER_CRITICAL(&lock);
    if (!saved || memcmp(saved_device.addr.val, address->val, 6) == 0) {
        if (!saved) saved_device.addr = *address;
        saved = bonded = true;
    }
    portEXIT_CRITICAL(&lock);
}

/**
 * @brief 清除连接状态及当前电量。
 */
void setup_set_disconnected(void)
{
    portENTER_CRITICAL(&lock); connected = false; battery_level = -1; portEXIT_CRITICAL(&lock);
}

/**
 * @brief 保存当前连接设备的有效电量。
 * @param level 电量百分比，有效范围为 0 至 100。
 */
void setup_set_battery_level(uint8_t level)
{
    if (level > 100) return;
    portENTER_CRITICAL(&lock);
    if (connected) battery_level = level;
    portEXIT_CRITICAL(&lock);
}

/**
 * @brief 从 NVS 恢复已选择设备及其地址类型。
 * @param address 设备地址；加载目标时为输出缓冲区。
 * @param type 输出参数，接收保存的蓝牙地址类型。
 * @param has_type 输出参数，表示是否找到已保存的地址。
 */
void setup_load_target(uint8_t address[6], uint8_t *type, bool *has_type)
{
    /* 启动时恢复上次选择的设备；没有保存记录时保留未选择状态。 */
    nvs_handle_t nvs;
    *has_type = false;
    if (nvs_open("remote", NVS_READONLY, &nvs) != ESP_OK) return;
    uint8_t stored[7]; size_t len = sizeof(stored);
    if (nvs_get_blob(nvs, "address", stored, &len) == ESP_OK && len == sizeof(stored)) {
        memcpy(address, stored, 6); *type = stored[6]; *has_type = true;
        memcpy(saved_device.addr.val, stored, 6); saved_device.addr.type = stored[6]; saved = true;
        size_t name_len = sizeof(saved_device.name);
        nvs_get_str(nvs, "name", saved_device.name, &name_len);
        char clean_name[sizeof(saved_device.name)] = {0};
        copy_utf8_name(clean_name, sizeof(clean_name), (const uint8_t *)saved_device.name, strlen(saved_device.name));
        memcpy(saved_device.name, clean_name, sizeof(saved_device.name));
        uint8_t value = 0; nvs_get_u8(nvs, "bonded", &value); bonded = value != 0;
        value = 0; nvs_get_u8(nvs, "custom_name", &value); custom_name = value != 0;
    }
    nvs_close(nvs);
}

/**
 * @brief 查询设置模式是否已启动。
 * @return 设置模式已启动时返回 true。
 */
bool setup_active(void) { return active; }
/**
 * @brief 查询已保存目标是否已被忘记。
 * @return 目标已被忘记时返回 true。
 */
bool setup_target_forgotten(void) { return forgotten; }
/**
 * @brief 查询是否正在取消配对。
 * @return 正在解绑时返回 true。
 */
bool setup_unpairing(void) { return unpairing; }

/**
 * @brief 更新设置页面使用的蓝牙扫描列表。
 * @param disc 扫描到的蓝牙广播信息。
 */
void setup_record_device(const struct ble_gap_disc_desc *disc)
{
    if (!active || !(disc->event_type == BLE_HCI_ADV_RPT_EVTYPE_ADV_IND ||
                     disc->event_type == BLE_HCI_ADV_RPT_EVTYPE_DIR_IND ||
                     disc->event_type == BLE_HCI_ADV_RPT_EVTYPE_SCAN_RSP)) return;
    struct ble_hs_adv_fields fields;
    if (ble_hs_adv_parse_fields(&fields, disc->data, disc->length_data) != 0) return;
    portENTER_CRITICAL(&lock);
    unsigned i;
    for (i = 0; i < count; ++i)
        if (devices[i].addr.type == disc->addr.type && memcmp(devices[i].addr.val, disc->addr.val, 6) == 0) break;
    TickType_t now = xTaskGetTickCount();
    /* 列表已满时只替换超过 15 秒未出现的最旧设备。 */
    if (i == count && count == MAX_DEVICES) {
        unsigned oldest = 0;
        for (unsigned j = 1; j < count; ++j)
            if (now - last_seen[j] > now - last_seen[oldest]) oldest = j;
        if (now - last_seen[oldest] >= pdMS_TO_TICKS(15000)) i = oldest;
    }
    if (i == count && count < MAX_DEVICES) ++count;
    if (i < count) {
        if (devices[i].addr.type != disc->addr.type || memcmp(devices[i].addr.val, disc->addr.val, 6) != 0) {
            memset(&devices[i], 0, sizeof(devices[i]));
            devices[i].addr = disc->addr;
        }
        last_seen[i] = now;
        devices[i].rssi = disc->rssi;
        if (fields.name && fields.name_len) {
            copy_utf8_name(devices[i].name, sizeof(devices[i].name), fields.name, fields.name_len);
        }
    }
    portEXIT_CRITICAL(&lock);
}

/* 设置页面嵌入固件，由 HTTP 服务直接返回，无需外部静态文件。 */
static const char page[] =
"<!doctype html><html lang='zh-CN'><meta name='viewport' content='width=device-width,initial-scale=1'><meta charset='utf-8'><title>遥控器设置</title>"
"<style>body{font-family:sans-serif;background:#f1f4ef;color:#182720;margin:0;padding:24px}main{max-width:600px;margin:auto}h1{font-size:28px}p{line-height:1.6;color:#526459}button{width:100%;text-align:left;padding:16px;margin:6px 0;border:1px solid #ccd9ce;border-radius:12px;background:white;font-size:16px;color:#182720}small{display:block;color:#627368;margin-top:5px}.saved-card{display:flex;align-items:center;justify-content:space-between;gap:16px}.saved-info{min-width:0;overflow-wrap:anywhere}.battery-status{display:flex;align-items:center;gap:8px;flex-shrink:0;font-size:14px;color:#182720}.battery-icon{position:relative;display:block;width:25px;height:13px;padding:2px;border:2px solid #182720;border-radius:3px;box-sizing:border-box}.battery-icon:after{content:'';position:absolute;right:-5px;top:3px;width:2px;height:5px;border-radius:0 1px 1px 0;background:#182720}.battery-fill{display:block;height:100%;background:#182720}.battery-unavailable{font-size:13px;color:#627368}dialog{box-sizing:border-box;width:min(420px,calc(100% - 32px));border:1px solid #ccd9ce;border-radius:16px;padding:24px;color:#182720;box-shadow:0 18px 60px #18272030}dialog::backdrop{background:#18272099}dialog h2{font-size:21px;margin:0 0 10px}dialog p{margin:0 0 18px}dialog input{box-sizing:border-box;width:100%;padding:12px;border:1px solid #aabdad;border-radius:8px;font-size:16px}dialog .dialog-error{min-height:1.3em;color:#a12d25;font-size:13px;margin:8px 0}.dialog-actions{display:flex;gap:10px}.dialog-actions button{text-align:center;margin:0}.dialog-actions .primary{background:#182720;color:white;border-color:#182720}</style>"
"<main><h1>蓝牙遥控器设置</h1><p>已配对的蓝牙设备</p><div id='connected'>正在获取设备信息...</div><button id='unpair' hidden>取消配对</button><p>请让遥控器进入配对模式，发现的设备会陆续显示。</p><button id='refresh'>重新扫描</button><div id='empty'>正在搜索附近的蓝牙设备...</div><div id='list'></div><p id='status'></p></main>"
"<dialog id='modal' aria-labelledby='modal-title' aria-describedby='modal-message'><form method='dialog'><h2 id='modal-title'></h2><p id='modal-message'></p><input id='modal-input' aria-label='设备名称' hidden><div id='modal-error' class='dialog-error' role='alert'></div><div class='dialog-actions'><button id='modal-cancel' type='button'>取消</button><button id='modal-confirm' class='primary' type='submit'>确认</button></div></form></dialog>"
"<script>"
"let busy=false;const rows=new Map(),status=document.querySelector('#status'),modal=document.querySelector('#modal'),modalInput=document.querySelector('#modal-input'),modalError=document.querySelector('#modal-error');"
"/** 打开页面内确认或名称输入弹窗，并返回用户选择。 */"
"function showModal(title,message,value){return new Promise(resolve=>{document.querySelector('#modal-title').textContent=title;document.querySelector('#modal-message').textContent=message;modalInput.hidden=value===undefined;modalInput.value=value||'';modalError.textContent='';let form=modal.querySelector('form');function finish(result){modal.close();resolve(result)}form.onsubmit=e=>{e.preventDefault();if(value!==undefined&&(!modalInput.value||new TextEncoder().encode(modalInput.value).length>31)){modalError.textContent='名称不能为空，最多 31 个 UTF-8 字节。';modalInput.focus();return}finish(value===undefined?true:modalInput.value)};document.querySelector('#modal-cancel').onclick=()=>finish(null);modal.oncancel=e=>{e.preventDefault();finish(null)};modal.showModal();if(value!==undefined){modalInput.focus();modalInput.select()}else document.querySelector('#modal-confirm').focus()})}"
"/** 清空当前列表并请求重新扫描附近设备。 */"
"document.querySelector('#refresh').onclick=async()=>{if(busy)return;busy=true;try{let r=await fetch('/refresh',{method:'POST'});if(!r.ok)throw Error();for(let row of rows.values())row.button.remove();rows.clear();document.querySelector('#empty').hidden=false;status.textContent='正在重新扫描...'}catch(e){status.textContent='无法重新扫描，请重试。'}finally{busy=false}};"
"/** 确认后取消设备配对并更新页面。 */"
"document.querySelector('#unpair').onclick=async()=>{if(busy||modal.open)return;if(!await showModal('取消配对','确定删除此设备的连接记录？'))return;busy=true;try{let r=await fetch('/unpair',{method:'POST'});if(!r.ok)throw Error();document.querySelector('#connected').textContent='暂无已配对或已选择的设备';document.querySelector('#unpair').hidden=true;status.textContent='已取消配对，可以重新选择设备。'}catch(e){status.textContent='取消配对失败，请重试。'}finally{busy=false}};"
"/** 确认选择设备，保存后显示重启提示。 */"
"async function selectDevice(d){if(busy||modal.open)return;if(!await showModal('连接设备','确定连接 '+(d.name||d.address)+'？'))return;busy=true;status.textContent='正在保存并重启...';try{let r=await fetch('/select',{method:'POST',body:d.address+','+d.type});if(!r.ok)throw Error();document.querySelector('main').innerHTML='<h1>设备正在重启</h1><p>设置已保存。设备重启后将尝试连接遥控器。</p><p>请关闭本页面。</p>'}catch(e){busy=false;status.textContent='保存失败，请重试。'}}"
"/** 定时获取并更新附近设备列表。 */"
"async function refreshDevices(){try{if(!busy&&!modal.open){let r=await fetch('/devices',{cache:'no-store'});if(!r.ok)throw Error();let devices=await r.json(),seen=new Set();for(let d of devices){let key=d.address+','+d.type,row=rows.get(key);seen.add(key);if(!row){let button=document.createElement('button'),name=document.createElement('span'),detail=document.createElement('small');button.append(name,detail);row={button,name,detail,device:d};button.onclick=()=>selectDevice(row.device);rows.set(key,row);document.querySelector('#list').append(button)}row.device=d;row.name.textContent=d.name||'未命名设备';row.detail.textContent=d.address+' · '+d.rssi+' dBm'}for(let [key,row] of rows)if(!seen.has(key)){row.button.remove();rows.delete(key)}document.querySelector('#empty').hidden=rows.size>0}}catch(e){status.textContent='搜索更新失败，请检查 WiFi。'}finally{setTimeout(refreshDevices,1000)}}"
"/** 定时更新已保存设备、配对状态和电量。 */"
"async function refreshSaved(){try{if(!busy&&!modal.open){let r=await fetch('/connected',{cache:'no-store'});if(!r.ok)throw Error();let c=await r.json(),v=document.querySelector('#connected');document.querySelector('#unpair').hidden=!c.saved;v.replaceChildren();if(c.saved){let b=document.createElement('button'),info=document.createElement('span'),n=document.createElement('span'),s=document.createElement('small'),battery=document.createElement('span');b.className='saved-card';info.className='saved-info';n.textContent=c.name||'未命名设备';s.textContent=c.address+' · '+(c.bonded?'已配对':'已选择，等待配对')+' · 点击修改名称';info.append(n,s);battery.className='battery-status';if(c.connected&&Number.isInteger(c.battery)){let icon=document.createElement('span'),fill=document.createElement('span'),label=document.createElement('span');icon.className='battery-icon';icon.setAttribute('aria-hidden','true');fill.className='battery-fill';fill.style.width=Math.max(0,Math.min(100,c.battery))+'%';icon.append(fill);label.textContent=c.battery+'%';battery.setAttribute('aria-label','电量 '+c.battery+'%');battery.append(icon,label)}else{battery.classList.add('battery-unavailable');battery.textContent=c.connected?'电量不可用':'未连接'}b.append(info,battery);b.onclick=async()=>{if(busy||modal.open)return;let name=await showModal('修改设备名称','最多 31 个 UTF-8 字节。',c.name||'');if(name===null)return;busy=true;try{let r=await fetch('/rename',{method:'POST',body:name});if(!r.ok)throw Error();status.textContent='名称已保存。';n.textContent=name}catch(e){status.textContent='名称保存失败，请重试。'}finally{busy=false}};v.append(b)}else v.textContent='暂无已配对或已选择的设备'}}catch(e){}finally{setTimeout(refreshSaved,3000)}}"
"refreshDevices();refreshSaved()</script></html>";

/**
 * @brief 返回内置的设置页面。
 * @param req 当前 HTTP 请求。
 * @return 处理成功返回 0，否则返回对应的状态码。
 */
static esp_err_t index_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, page, HTTPD_RESP_USE_STRLEN);
}

/**
 * @brief 返回扫描到的设备列表。
 * @param req 当前 HTTP 请求。
 * @return 处理成功返回 0，否则返回对应的状态码。
 */
static esp_err_t devices_handler(httpd_req_t *req)
{
    struct device snapshot[MAX_DEVICES]; unsigned n;
    /* 复制扫描结果后再生成 JSON，避免长时间占用共享状态的锁。 */
    portENTER_CRITICAL(&lock); n = count; memcpy(snapshot, devices, n * sizeof(*snapshot)); portEXIT_CRITICAL(&lock);
    cJSON *array = cJSON_CreateArray();
    if (!array) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    for (unsigned i = 0; i < n; ++i) {
        char addr[18]; uint8_t *a = snapshot[i].addr.val;
        snprintf(addr, sizeof(addr), "%02X:%02X:%02X:%02X:%02X:%02X", a[5],a[4],a[3],a[2],a[1],a[0]);
        cJSON *item = cJSON_CreateObject();
        if (!item) continue;
        cJSON_AddStringToObject(item, "name", snapshot[i].name);
        cJSON_AddStringToObject(item, "address", addr);
        cJSON_AddNumberToObject(item, "type", snapshot[i].addr.type);
        cJSON_AddNumberToObject(item, "rssi", snapshot[i].rssi);
        cJSON_AddItemToArray(array, item);
    }
    char *json = cJSON_PrintUnformatted(array); cJSON_Delete(array);
    if (!json) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    httpd_resp_set_type(req, "application/json; charset=utf-8"); httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t rc = httpd_resp_sendstr(req, json); free(json); return rc;
}

/**
 * @brief 返回已保存设备、连接状态及电量。
 * @param req 当前 HTTP 请求。
 * @return 处理成功返回 0，否则返回对应的状态码。
 */
static esp_err_t connected_handler(httpd_req_t *req)
{
    struct device snapshot; bool is_saved, is_bonded, is_connected; int battery;
    portENTER_CRITICAL(&lock);
    snapshot = saved_device; is_saved = saved; is_bonded = bonded;
    is_connected = connected && is_saved && memcmp(connected_device.addr.val, saved_device.addr.val, 6) == 0 &&
                   connected_device.addr.type == saved_device.addr.type;
    /* 只为当前连接的已保存设备提供电量，防止显示其他设备的数据。 */
    battery = is_connected ? battery_level : -1;
    portEXIT_CRITICAL(&lock);
    cJSON *object = cJSON_CreateObject();
    if (!object) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    cJSON_AddBoolToObject(object, "saved", is_saved);
    cJSON_AddBoolToObject(object, "bonded", is_bonded);
    cJSON_AddBoolToObject(object, "connected", is_connected);
    if (battery >= 0) cJSON_AddNumberToObject(object, "battery", battery);
    else cJSON_AddNullToObject(object, "battery");
    if (is_saved) {
        char addr[18]; uint8_t *a = snapshot.addr.val;
        snprintf(addr, sizeof(addr), "%02X:%02X:%02X:%02X:%02X:%02X", a[5], a[4], a[3], a[2], a[1], a[0]);
        cJSON_AddStringToObject(object, "name", snapshot.name);
        cJSON_AddStringToObject(object, "address", addr);
    }
    char *json = cJSON_PrintUnformatted(object); cJSON_Delete(object);
    if (!json) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    httpd_resp_set_type(req, "application/json; charset=utf-8"); httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t rc = httpd_resp_sendstr(req, json); free(json); return rc;
}

/* 延迟重启，让设备选择请求有时间把结果返回给浏览器。 */
/**
 * @brief 等待 HTTP 响应发送后重启设备。
 * @param arg 回调或任务的用户参数，未使用时忽略。
 */
static void restart_task(void *arg) { (void)arg; vTaskDelay(pdMS_TO_TICKS(1000)); esp_restart(); }

/**
 * @brief 在需要时恢复设置模式的蓝牙扫描。
 * @return NimBLE 扫描启动状态码。
 */
static int resume_setup_scan(void)
{
    if (ble_gap_disc_active()) return 0;
    struct ble_gap_disc_params params = {0};
    params.itvl = 0x80;
    params.window = 0x20;
    return ble_gap_disc(scan_address_type, BLE_HS_FOREVER, &params, setup_scan_callback, NULL);
}

/**
 * @brief 清空扫描列表并重新开始扫描。
 * @param req 当前 HTTP 请求。
 * @return 处理成功返回 0，否则返回对应的状态码。
 */
static esp_err_t refresh_handler(httpd_req_t *req)
{
    portENTER_CRITICAL(&lock);
    count = 0;
    memset(devices, 0, sizeof(devices));
    portEXIT_CRITICAL(&lock);
    int rc = resume_setup_scan();
    if (rc && rc != BLE_HS_EALREADY) {
        ESP_LOGW(TAG, "Could not resume scanning: %d", rc);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Scan could not start");
    }
    return httpd_resp_sendstr(req, "OK");
}

/**
 * @brief 取消蓝牙配对并清除已保存设备信息。
 * @param req 当前 HTTP 请求。
 * @return 处理成功返回 0，否则返回对应的状态码。
 */
static esp_err_t unpair_handler(httpd_req_t *req)
{
    struct device device; bool has_device;
    portENTER_CRITICAL(&lock);
    device = saved_device; has_device = saved;
    portEXIT_CRITICAL(&lock);
    if (!has_device) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No saved device");

    /* 先阻止自动重连并停止扫描，再删除蓝牙配对和已保存的设备信息。 */
    unpairing = true;
    forgotten = true;
    ble_gap_disc_cancel();
    ble_gap_conn_cancel();
    struct ble_gap_conn_desc desc;
    ble_addr_t address = device.addr;
    if (ble_gap_conn_find_by_addr(&device.addr, &desc) == 0) address = desc.peer_id_addr;
    int rc = ble_gap_unpair(&address);
    if (rc && rc != BLE_HS_ENOENT) {
        ESP_LOGW(TAG, "Unpair failed: %d", rc);
        forgotten = false;
        unpairing = false;
        resume_setup_scan();
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Unpair failed");
    }
    nvs_handle_t nvs; esp_err_t err = nvs_open("remote", NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        const char *keys[] = {"address", "name", "bonded", "custom_name"};
        for (unsigned i = 0; i < sizeof(keys) / sizeof(keys[0]); ++i) {
            err = nvs_erase_key(nvs, keys[i]);
            if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) break;
            err = ESP_OK;
        }
        if (err == ESP_OK) err = nvs_commit(nvs);
        nvs_close(nvs);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not clear remote settings: %s", esp_err_to_name(err));
        forgotten = false;
        unpairing = false;
        resume_setup_scan();
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Could not clear settings");
    }
    portENTER_CRITICAL(&lock);
    saved = bonded = custom_name = connected = false;
    battery_level = -1;
    memset(&saved_device, 0, sizeof(saved_device));
    portEXIT_CRITICAL(&lock);
    unpairing = false;
    rc = resume_setup_scan();
    if (rc && rc != BLE_HS_EALREADY) ESP_LOGW(TAG, "Could not resume scanning: %d", rc);
    return httpd_resp_sendstr(req, "OK");
}

/**
 * @brief 校验并保存用户设置的设备名称。
 * @param req 当前 HTTP 请求。
 * @return 处理成功返回 0，否则返回对应的状态码。
 */
static esp_err_t rename_handler(httpd_req_t *req)
{
    /* 校验名称后再写入 NVS，并同步已保存和当前连接的显示名称。 */
    char name[sizeof(saved_device.name)] = {0}, clean[sizeof(name)] = {0};
    if (req->content_len <= 0 || req->content_len >= sizeof(name))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Name must fit in 31 UTF-8 bytes");
    int used = 0;
    while (used < req->content_len) {
        int n = httpd_req_recv(req, name + used, req->content_len - used);
        if (n <= 0) return ESP_FAIL;
        used += n;
    }
    if (memchr(name, 0, used) || !copy_utf8_name(clean, sizeof(clean), (const uint8_t *)name, used))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid UTF-8 name");
    portENTER_CRITICAL(&lock); bool has_device = saved; portEXIT_CRITICAL(&lock);
    if (!has_device) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No saved device");
    nvs_handle_t nvs; esp_err_t rc = nvs_open("remote", NVS_READWRITE, &nvs);
    if (rc == ESP_OK) {
        rc = nvs_set_str(nvs, "name", clean);
        if (rc == ESP_OK) rc = nvs_set_u8(nvs, "custom_name", 1);
        if (rc == ESP_OK) rc = nvs_commit(nvs);
        nvs_close(nvs);
    }
    if (rc != ESP_OK) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Save failed");
    portENTER_CRITICAL(&lock);
    memcpy(saved_device.name, clean, sizeof(clean));
    if (connected) memcpy(connected_device.name, clean, sizeof(clean));
    custom_name = true;
    portEXIT_CRITICAL(&lock);
    return httpd_resp_sendstr(req, "OK");
}
/**
 * @brief 保存用户选择的设备并安排重启。
 * @param req 当前 HTTP 请求。
 * @return 处理成功返回 0，否则返回对应的状态码。
 */
static esp_err_t select_handler(httpd_req_t *req)
{
    char body[32];
    if (req->content_len <= 0 || req->content_len >= sizeof(body)) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid selection");
    int used = 0;
    while (used < req->content_len) { int n = httpd_req_recv(req, body + used, req->content_len - used); if (n <= 0) return ESP_FAIL; used += n; }
    body[used] = 0;
    unsigned a[6], type; char extra;
    if (sscanf(body, "%2x:%2x:%2x:%2x:%2x:%2x,%u%c", &a[5],&a[4],&a[3],&a[2],&a[1],&a[0],&type,&extra) != 7 || type > 1)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid selection");
    uint8_t stored[7]; for (int i = 0; i < 6; ++i) stored[i] = a[i]; stored[6] = type;
    /* 只允许选择扫描列表中的设备，保存地址后重启并发起连接。 */
    bool found = false; struct device selected = {0};
    portENTER_CRITICAL(&lock);
    for (unsigned i = 0; i < count; ++i) if (devices[i].addr.type == type && memcmp(devices[i].addr.val, stored, 6) == 0) { selected = devices[i]; found = true; break; }
    portEXIT_CRITICAL(&lock);
    if (!found) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Device no longer available");
    nvs_handle_t nvs; esp_err_t rc = nvs_open("remote", NVS_READWRITE, &nvs);
    if (rc == ESP_OK) { rc = nvs_set_blob(nvs, "address", stored, sizeof(stored)); if (rc == ESP_OK) rc = nvs_set_str(nvs, "name", selected.name); if (rc == ESP_OK) rc = nvs_set_u8(nvs, "bonded", 0); if (rc == ESP_OK) rc = nvs_set_u8(nvs, "custom_name", 0); if (rc == ESP_OK) rc = nvs_commit(nvs); nvs_close(nvs); }
    if (rc != ESP_OK) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Save failed");
    if (xTaskCreate(restart_task, "setup_restart", 2048, NULL, 5, NULL) != pdPASS) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Restart failed");
    return httpd_resp_sendstr(req, "OK");
}

/**
 * @brief 启动设置热点、HTTP 服务及设备扫描。
 * @param own_addr_type 本机蓝牙地址类型。
 * @param scan_cb 处理扫描结果的 GAP 回调。
 */
void setup_start(uint8_t own_addr_type, ble_gap_event_fn *scan_cb)
{
    /* 设置模式仅启动一次，同时复用蓝牙扫描结果供网页展示。 */
    if (active) return;
    active = true;
    scan_address_type = own_addr_type;
    setup_scan_callback = scan_cb;
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    wifi_config_t config = { .ap = { .ssid = "MiRemote-Setup", .password = "miremote123", .ssid_len = 0, .channel = 1, .max_connection = 4, .authmode = WIFI_AUTH_WPA2_PSK } };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &config));
    ESP_ERROR_CHECK(esp_wifi_start());
    httpd_handle_t server = NULL; httpd_config_t http_config = HTTPD_DEFAULT_CONFIG();
    http_config.stack_size = 6144;
    ESP_ERROR_CHECK(httpd_start(&server, &http_config));
    const httpd_uri_t index = { .uri = "/", .method = HTTP_GET, .handler = index_handler };
    const httpd_uri_t status = { .uri = "/connected", .method = HTTP_GET, .handler = connected_handler };
    const httpd_uri_t list = { .uri = "/devices", .method = HTTP_GET, .handler = devices_handler };
    const httpd_uri_t select = { .uri = "/select", .method = HTTP_POST, .handler = select_handler };
    const httpd_uri_t rename = { .uri = "/rename", .method = HTTP_POST, .handler = rename_handler };
    const httpd_uri_t refresh = { .uri = "/refresh", .method = HTTP_POST, .handler = refresh_handler };
    const httpd_uri_t unpair = { .uri = "/unpair", .method = HTTP_POST, .handler = unpair_handler };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &index)); ESP_ERROR_CHECK(httpd_register_uri_handler(server, &status)); ESP_ERROR_CHECK(httpd_register_uri_handler(server, &list)); ESP_ERROR_CHECK(httpd_register_uri_handler(server, &select));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &rename));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &refresh));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &unpair));
    ble_gap_disc_cancel();
    struct ble_gap_disc_params params = {0};
    /* Leave radio time available for the setup AP while scanning. */
    params.itvl = 0x80;
    params.window = 0x20;
    params.filter_duplicates = 0;
    int rc = ble_gap_disc(own_addr_type, BLE_HS_FOREVER, &params, scan_cb, NULL);
    if (rc) ESP_LOGE(TAG, "Setup scan failed: %d", rc);
    ESP_LOGI(TAG, "Connect to MiRemote-Setup and open http://192.168.4.1/");
}
