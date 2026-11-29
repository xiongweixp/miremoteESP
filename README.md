# 小米蓝牙语音遥控器 USB 接收方案

![小米蓝牙语音遥控器 USB 接收方案](banner.png)

使用 ESP32-S3 连接小米蓝牙语音遥控器，将遥控器按键和语音转换为电脑可识别的 USB 键盘和麦克风。固件支持此前测试的小米蓝牙语音遥控器和小米蓝牙遥控器 2 Pro，一次连接一个选定的遥控器。

```text
小米蓝牙语音遥控器 -- BLE --> ESP32-S3 -- USB --> 电脑
                                                ├─ 键盘按键
                                                └─ 麦克风音频
```

## 功能

- 通过蓝牙低功耗（BLE）连接遥控器，保存选择并在启动或断线后自动重连。
- 将支持的遥控器按键转换为 USB 键盘按键和快捷键。
- 按住语音键时接收遥控器音频，解码后作为 USB 麦克风输出；没有语音时输出静音。
- 支持小米蓝牙语音遥控器，以及小米蓝牙遥控器 2 和 2 Pro，按连接设备的服务自动选择音频路径；一次连接一个选定的遥控器。
- 通过开发板热点和网页扫描、选择、重命名或取消配对遥控器。

## 遥控器对比

| 项目 | 小米蓝牙语音遥控器 | 小米蓝牙遥控器 2 / 2 Pro |
| --- | --- | --- |
| 参考价格 | 二手约 20 元 | 约 99 元 |
| 语音传输 | BLE HID 报告 | BLE ATVV 1.0 服务 |
| 语音编码 | mSBC | ADPCM，测试中为 16 kHz |

价格仅供参考，随购买渠道和时间变化；ESP32-S3 开发板需另购。遥控器的不同版本可能使用不同协议，表格描述的是本项目实际测试的设备。

## 准备

- 小米蓝牙语音遥控器及电池。
- 带原生 USB/OTG 接口的 ESP32-S3 开发板，以及支持数据传输的 USB 线。
- 安装 ESP-IDF 5.3 或 5.4 的电脑。首次构建需要联网下载 `espressif/esp_tinyusb` 组件。

ESP-IDF 5.4.2 开发工具链可从百度网盘下载：[`esp-idf-v5.4.2.tar.gz`](https://pan.baidu.com/s/1ywd1yaS2BiW3awkteKu1oQ?pwd=agpi)，提取码：`agpi`。

本项目针对已验证的遥控器语音格式和按键报告实现。其他 BLE 遥控器即使能够连接，也可能需要适配；不支持经典蓝牙遥控器或需要输入、确认密码的配对方式。

### 在 WSL 中安装 ESP-IDF

以下以 Ubuntu WSL 2 和 ESP-IDF 5.4.2 为例。先在 WSL 终端安装依赖：

```bash
sudo apt update
sudo apt install -y git wget flex bison gperf python3 python3-venv python3-pip cmake ninja-build ccache libffi-dev libssl-dev dfu-util libusb-1.0-0
```

将下载的 `esp-idf-v5.4.2.tar.gz` 放到 WSL 可访问的位置，然后解压到 `~/esp`。例如文件在 Windows 的下载目录中：

```bash
mkdir -p ~/esp
tar -xzf '/mnt/c/Users/Windows用户名/Downloads/esp-idf-v5.4.2.tar.gz' -C ~/esp
```

将路径替换为实际位置，并检查解压后的目录名。以下假设目录为 `~/esp/esp-idf`；如果目录名不同，请相应调整路径。安装 ESP32-S3 所需工具和 Python 环境：

```bash
cd ~/esp/esp-idf
./install.sh esp32s3
. ./export.sh
```

安装过程需要联网下载工具和 Python 依赖。后续每次打开新的 WSL 终端进行构建或烧录前，都需要运行 `. ~/esp/esp-idf/export.sh`。若解压包缺少子模块，或安装时提示子模块版本不匹配，请按 ESP-IDF 的提示补齐与该版本匹配的子模块。

## 编译与烧录

### Windows 11 + WSL 连接开发板

在 WSL 2 中烧录时，需要先把开发板的 USB 串口设备从 Windows 附加到 WSL：

1. 在 Windows 的 CMD 或 PowerShell 中使用 `winget install usbipd` 安装 [usbipd-win](https://github.com/dorssel/usbipd-win)，并启动已安装 ESP-IDF 的 WSL 2 发行版。
2. 用支持数据传输的 USB 线将开发板的 USB COM/串口接口连接到电脑。在 Windows PowerShell 中运行 `usbipd list`，找到对应设备的 `BUSID`。
3. 首次共享该设备时，以管理员身份打开 PowerShell，运行以下命令，将 `4-4` 替换为实际 `BUSID`：

   ```powershell
   usbipd bind --busid 4-4
   ```

4. 保持 WSL 运行，在 Windows PowerShell 中附加设备：

   ```powershell
   usbipd attach --wsl --busid 4-4
   ```

5. 在 WSL 终端运行 `ls /dev/ttyACM* /dev/ttyUSB*`，确认串口路径，例如 `/dev/ttyACM0` 或 `/dev/ttyUSB0`。忽略不存在的设备类型提示，并在下面的烧录命令中使用实际路径。

设备拔出、复位后若从 WSL 消失，请重新用 `usbipd list` 检查 `BUSID` 并执行 `attach`。烧录完成后，可在 Windows PowerShell 中运行 `usbipd detach --busid 4-4` 将设备交还 Windows。作为键盘和麦克风使用时，原生 USB/OTG 接口应连接到 Windows，无需附加到 WSL。

### 构建与烧录

在项目目录中运行，按实际安装位置修改 ESP-IDF 环境脚本路径和串口：

```bash
. ~/esp/esp-idf/export.sh
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

`monitor` 中按 `Ctrl+]` 退出。固件使用较大的应用分区，升级时请使用完整的 `idf.py flash`，同时烧录分区表和固件。

如果无法进入烧录模式，可以尝试按住 BOOT、按一下 RESET，再松开 BOOT。Linux 串口权限不足时，可将当前用户加入 `dialout` 组后重新登录。ESP-IDF 子模块应使用其主仓库指定的版本。

已有 `sdkconfig` 的项目不会自动采用新的默认值；如果设置页面出现 HTTP 431，可在 `idf.py menuconfig` 的 HTTP Server 配置中将最大请求头长度设为 4096。

## 配对遥控器

1. 启动开发板后按一下连接 GPIO0 的 BOOT 键，进入设置模式。上电或复位时不要按住 BOOT。
2. 用手机或电脑连接 Wi-Fi 热点 `MiRemote-Setup`，密码为 `miremote123`。该热点不提供互联网，请在系统提示时选择保持连接。
3. 打开 [http://192.168.4.1/](http://192.168.4.1/)，让遥控器进入蓝牙配对模式，在扫描列表中选择遥控器。
4. 开发板保存选择后自动重启并尝试配对。之后会自动扫描并连接已选择的设备。

设置页面还可以重新扫描、修改显示名称和取消配对。取消配对会删除开发板保存的连接记录；如果遥控器仍保留旧配对，可能需要让它重新进入配对模式。列表包含附近广播的 BLE 设备，不保证全部是遥控器；已连接或未进入配对模式的设备可能不会出现。

已配对设备连接后，设置页面会显示遥控器报告的电量；固件在每次连接时读取一次。如果遥控器没有提供标准电池电量或读取失败，页面显示“电量不可用”；断开连接时显示“未连接”。

## 使用

用数据线将开发板的原生 USB/OTG 接口连接到电脑。系统应识别出 USB 键盘和 USB Audio 1.0 麦克风；在录音或语音应用中选择该麦克风，然后按住遥控器语音键说话。音频格式为 16 kHz、16 位、单声道。USB COM 接口通常用于烧录和日志，未必能作为键盘和麦克风接口。

配合微信输入法或豆包输入法的语音功能使用时，在输入法设置中找到语音快捷键设置，按一下遥控器的麦克风键，将快捷键设置为右 Ctrl + 右 Win。再选择小米蓝牙语音遥控器作为输入设备。

当前遥控器按键映射如下：

| 遥控器按键 | 电脑接收的按键 |
| --- | --- |
| 语音键 | 右 Ctrl + 右 Win |
| TV 键 | 左 Win + 左 Shift + F23（Copilot 键） |
| 上、下、左、右 | 对应方向键 |
| 中间确认键 | Enter |
| 电源键 | Esc |
| 回退键 | Backspace |
| 音量加 / 音量减 | 左 Ctrl + Y / 左 Ctrl + Z |
| 主页键 / 菜单键 | 左 Ctrl + C / 左 Ctrl + V |

应用可按需绑定这些快捷键。设备根据 HID Report Map 和 Report Reference 识别标准键盘报告及已测试的 ATVV 遥控器键盘报告；无法识别或存在多个匹配报告时，不会转发键盘按键。ATVV 语音使用 10 倍增益并限制峰值，8 kHz 音频会转换为 16 kHz USB 输出。

## 排查

- **找不到遥控器**：确认它处于配对模式并靠近开发板，尝试网页上的“重新扫描”。随机变化的蓝牙地址可能影响重连。
- **电脑没有识别键盘或麦克风**：检查数据线和开发板使用的 USB 接口，确认连接的是原生 USB/OTG 接口。
- **没有语音**：确认电脑选择了开发板的 USB 麦克风，并在说话时按住语音键。查看串口日志中的 `ATT MTU exchange`；HID 语音需要 MTU 至少为 63，已测试的二代遥控器发送 120 字节 ATVV 音频包，需要至少 123。
- **按键无响应**：查看串口 `ble_scan` 日志，检查是否识别到唯一的标准键盘输入报告；其他遥控器可能需要调整报告解析或映射。

## 第三方代码

mSBC 解码器来自 BlueZ SBC 2.1，许可证见 [`main/sbc/COPYING.LIB`](main/sbc/COPYING.LIB)。
