# ESP32-C3 + ULN2003 + 28BYJ-48 步进电机

用 ESP32-C3 驱动 ULN2003 达林顿阵列板上的 28BYJ-48 五线单极步进电机。
带串口命令、绝对位置、速度设置和开机 90° 往返演示。

## 接线

| 28BYJ-48 / ULN2003 | ESP32-C3 |
|---|---|
| IN1 | GPIO4 |
| IN2 | GPIO5 |
| IN3 | GPIO6 |
| IN4 | GPIO7 |
| VCC (红) | **外部 5V**（不要用 3V3） |
| GND | 与 ESP32-C3 共地 |

ULN2003 板上的 4 个跳线帽保持短接（电机直接插板上）。
GPIO 与引脚方向可在 `idf.py menuconfig` → *Stepper (28BYJ-48 + ULN2003)* 里改。

**注意**：28BYJ-48 工作电流约 200–300 mA/相，必须用独立 5V 电源，不能从开发板 3V3 取电；
长时间静止时建议 `release` 断电，否则电机和 ULN2003 都会发热。

## 参数

- 28BYJ-48：内部 32 步/圈，减速比 1:64 → **2048 整步/输出圈，半步驱动 4096 半步/圈**
- 默认速度 10 RPM（输出轴），可在 1–60 RPM 之间调整
- 驱动方式：8 拍半步序列表，按时间片推进，阻塞式任务（优先级 5）

## 编译与烧录

本机使用 `G:\Espressif\frameworks\esp-idf-v5.5.2`，包装脚本：
`C:\Users\Administrator\AppData\Local\Temp\idf55.bat`

```bat
set IDF_PROJECT_DIR=C:\Users\Administrator\pi-cwd-20260603\ESP32-C3-ULN2003
%TEMP%\idf55.bat set-target esp32c3
%TEMP%\idf55.bat build
%TEMP%\idf55.bat -p COMx flash monitor
```

## 串口命令（USB Serial/JTAG，115200）

```
step <n>      相对移动 n 个半步（负数反转，4096 = 一圈）
goto <n>      移动到绝对半步位置
deg <d>       移动 d 度（+ 顺时针）
speed <rpm>   设置输出轴转速
stop          停止并断电
run / hold    开/关开机演示（90° 往返）
release       断电（无保持力矩）
status        打印位置/速度/是否运行
help          帮助
```

## 结构

```
main/
  main.c        控制台 + 初始化
  stepper.c/.h  半步驱动、运动任务、位置跟踪
  Kconfig.projbuild  引脚、每圈半步数、默认转速、演示开关
```

## 已验证

- `idf.py build` 通过（ESP-IDF v5.5.2，target esp32c3），产物 `build/esp32-c3-uln2003.bin`
- 未经实机验证：上电方向、最大不失步转速取决于电源与电机个体

## 网页烧录（GitHub Actions + ESP Web Tools）

仓库自带 `.github/workflows/build.yml`：push 到 main 后在该 runner 的 `espressif/idf:release-v5.5`
容器里编译，用 esptool 合并成单镜像 `docs/firmware.bin`，连同 `docs/index.html` 发布到 GitHub Pages。
打开 Pages 地址即可用浏览器烧录（Chrome / Edge，WebSerial 需要 HTTPS，Pages 默认满足）。

一次性设置：仓库 Settings → Pages → Source 选 **GitHub Actions**，然后 push。

本地等价命令：

```bat
cd build
python -m esptool --chip esp32c3 merge_bin -o ..\docs\firmware.bin ^
  0x0 bootloader\bootloader.bin ^
  0x8000 partition_table\partition-table.bin ^
  0x10000 esp32-c3-uln2003.bin
```

注意：`docs/firmware.bin` 由 CI 生成，不进 git（`.gitignore` 里的 `*.bin`）；manifest 的
`offset` 为 0 表示整片合并镜像，与上面的 merge 命令对应。

## 控制层（L1）

- **运动规划**：单运动任务 + 命令队列；梯形加减速（起步/收尾各 `CONFIG_STEPPER_ACCEL_STEPS` 半步，默认 256，速度从 25% 巡航升到巡航值），高速不丢步。
- **停止语义**：
  - `stop`：按 15%/步 衰减减速，保留位置；
  - `abort` / `release`：立即停止并断开线圈。
- **软限位**：`CONFIG_STEPPER_LIMIT_MIN/MAX`，越界的 `step/goto` 直接返回 `ESP_ERR_INVALID_ARG`。
- **持久化**：位置与巡航速度存 NVS（`CONFIG_STEPPER_PERSIST`），重启后接着走；`zero` 把当前位置定义为 0。
- **看门狗**：步进循环每 40 步让出 1ms，避免高频步进饿死 IDLE 触发 TWDT。

### 单位换算

| 单位 | 含义 | 换算 |
|---|---|---|
| 半步 | 驱动最小单位 | 1 圈 = 4096 半步（28BYJ-48 半步驱动） |
| 度 | 输出轴角度 | 半步 = 度 × 4096 / 360 |
| 毫米 | 直线位移 | 需要机械参数：mm = 半步 / 4096 × 丝杠导程(mm) |

没有丝杠/皮带轮参数时，毫米没有意义；当前指令统一用半步与度。

### 命令

```
step <n>  goto <n>  deg <d>  speed <rpm>
stop  abort  run  hold  release  zero  limit <min> <max>  status  help
```

当前控制入口只有 USB 串口（设备 WiFi 受限，暂不做 HTTP/MQTT）。

### 串口命令补充

- `jog <+1|-1|0>`：连续正转/反转/停，速度用 `speed` 设；到软限位自动停并断线圈。
- `cfg`：打印 GPIO、每圈半步数、加减速步数、是否持久化。
- 串口 115200，USB Serial/JTAG，无换行要求（`\r` 或 `\r\n` 均可）。

### 串口输入说明

控制台按字节读取，CR（0x0D）、LF（0x0A）或 CRLF 都会结束一行；
输入会回显，支持退格（0x08/0x7F）。Arduino 监视器、PuTTY（CR）、SecureCRT 等都能直接用。

### 转速上限

28BYJ-48 在 5 V + ULN2003 下约 350 半步/秒就会失步（4096 半步/圈 ≈ 5.1 RPM）。
固件用 `CONFIG_STEPPER_MAX_PPS`（默认 350）硬限速，默认巡航 5 RPM；
4 个 LED 看起来“全亮”是高频步进的视觉暂留，不代表四相同时导通。
要更快需要 12 V 电源并调高 `max_pps`。
