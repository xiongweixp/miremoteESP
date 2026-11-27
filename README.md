# ESP32-S3 USB HID 键盘验证（ESP-IDF）

ESP32-S3 的原生 USB 接口模拟键盘。按一下连接 GPIO0 的 BOOT 键，电脑会收到 `hello esp` 和回车；长按不会重复。请确认开发板的 BOOT 键连接 GPIO0，并且上电或复位时没有按住它。

## 编译和烧录

需要 ESP-IDF 5.3 或 5.4，以及访问组件仓库的网络。首次构建会自动下载 `espressif/esp_tinyusb`。在 WSL 终端运行：

```bash
. ~/esp/esp-idf/export.sh
cd /home/xiongweixp/Documents/ai_projects/miremote
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

将 `/dev/ttyACM0` 替换为 USB COM 接口实际对应的端口。`monitor` 中按 `Ctrl+]` 退出。若提示无串口权限，运行 `sudo usermod -aG dialout "$USER"`，然后退出并重新进入 WSL。若无法连接，按住 BOOT、按一下 RESET、松开 BOOT 后重试烧录。

## 验证

USB COM 接口用于烧录和日志；另外用支持数据的 USB 线将开发板的原生 USB/OTG 接口连接到电脑。等待系统识别键盘，打开文本编辑器并选中输入区，按一下 BOOT 键。文本基于美式键盘布局。

启动后设备会扫描并尝试连接 BLE 地址 `08:EB:29:52:1F:39`，配对后订阅 HID 输入报告。按下和松开按钮时，串口 `ble_scan` 日志会输出报告的句柄和十六进制字节；字节含义取决于设备的 HID 报告格式。断开后会重新扫描。目标设备需要处于广播或配对状态；ESP32-S3 不支持经典蓝牙。当前仅支持无需输入或确认密码的配对。

该遥控器句柄 47 的标准键盘报告中，F5 按下和松开会转换为 USB 键盘左 Ctrl+F20 的按下和松开；`52`、`51`、`50`、`4f` 分别转发为上、下、左、右方向键，`28` 转发为 Enter，`66`（标准 HID Power 键）转发为 Esc，`f1` 转发为 Backspace，`80` 和 `81` 分别转发为左 Ctrl+Y 和左 Ctrl+Z，`4a` 转发为左 Ctrl+C，`65`（Menu）转发为左 Ctrl+V。蓝牙断开时会释放这些按键。

若 HID 接口连接 Windows，可直接在 Windows 的文本编辑器中验证，不需要将 HID 设备附加给 WSL。若电脑未识别键盘，请检查数据线和原生 USB 接口；USB COM 接口一般不能用于 HID。

ESP-IDF 的子模块应使用主仓库指定的版本。若构建提示子模块缺失或版本不匹配，请先处理 ESP-IDF 安装，不要忽略报错。
