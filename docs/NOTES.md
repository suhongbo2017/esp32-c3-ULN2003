# 硬件调试记录

## 2026-12-02 首烧崩溃：Stack protection fault in _vfprintf_r

现象：烧录后反复重启，`Guru Meditation (Stack protection fault)`，任务 `main`，
崩溃地址落在 newlib `vfprintf.c`。

排查：
- 第一处：`app_main` 里直接打印帮助文本（多行 printf），主任务栈 3584 字节放不下。
  把打印移到 console 任务、主任务栈提到 8192 后**仍然崩溃**。
- 根因：`usb_serial_jtag_vfs_use_driver()`。在 `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y`
  下控制台已经就绪，再把它切到 VFS 驱动后，主任务里的第一句 `ESP_LOGI()`
  在 `_vfprintf_r` 里触发栈保护异常（SP 低于栈底）。
- 修复：**不要调用** `usb_serial_jtag_vfs_use_driver()`；stdin/stdout 用默认控制台即可，
  `fgets()` 正常工作。

验证（COM27 实机）：`hold` → `status`（position=0）→ `deg 360` → `speed 20` → `deg 360`，
日志出现 `stepper: position 4096 (1.00 rev)`，位置持续递增。

已知无关痛痒：控制台每行会多打印一次 `motor>`（终端回显 + 提示符），不影响命令。
