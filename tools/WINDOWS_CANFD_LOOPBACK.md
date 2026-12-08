# Windows CAN FD 回环测试

在 Windows x64 上插入一只已由 WinUSB 驱动识别的 Candlelight / gs_usb CAN FD 模块，并关闭正在占用它的 CAN 软件。在仓库根目录的 PowerShell 中运行：

```powershell
.\tools\run_windows_canfd_loopback.cmd
```

首次启动会从本仓库的 [GitHub Release](https://github.com/lst92991-eng/agv-chassis-at32f456/releases/tag/windows-canfd-loopback-v1) 下载免安装包并校验 SHA-256。测试默认以 500 kbit/s 仲裁、4 Mbit/s 数据、ISO CAN FD+BRS 运行 600 帧，目标节奏为 60 帧/秒。它使用适配器内部回环，模块只需接 USB。结果保存在 `%LOCALAPPDATA%\AGV-CANFD\windows-loopback-v1\logs`。

比较不同发送节奏下的首次错误位置：

```powershell
.\tools\run_windows_canfd_loopback.cmd --rate 20 --frames 600
.\tools\run_windows_canfd_loopback.cmd --rate 60 --frames 600
```

每份报告记录实际位时序、收发帧数、首个失败帧、错误原文和经过时间。如果第一次出错后下一轮连首帧也发不出，重新插拔 USB 后再试。内部回环结果用于验证适配器和 Windows USB 链路，和 AT32 的实线通信另行验证。

使用系统 Python 时，安装 `python-can-gs-usb-fd==0.2.0` 后可运行 `python .\tools\windows_canfd_loopback.py --loopback --report`。
