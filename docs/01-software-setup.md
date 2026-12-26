# 1. 软件环境

一套 Python 3.11 环境，仿真、训练、上位机工具和固件编译都用它。macOS（Apple Silicon）上验证过；Linux 应该也能用，没有试过。

```bash
bash scripts/setup_host.sh
```

它会建 `.venv` 并安装 [`requirements.txt`](../requirements.txt) 里的包：MuJoCo 3.2.7、PyTorch 2.5.1、NumPy、pyserial、Pillow、PlatformIO 6.1.16。

下面的命令都在仓库根目录运行，直接写 `.venv/bin/python`，不需要先激活环境。

## 1.1 自检（不需要硬件）

检查仿真模型，并让它在地面上站 2 秒：

```bash
.venv/bin/python model/check.py
```

检查上机策略的导出：

```bash
.venv/bin/python -I sim/onboard/check_vectors.py sim/onboard/niuniu_walk_base
```

固件的本机测试（用系统的 C++ 编译器，约几秒）：

```bash
bash firmware/test/run_native.sh
```

## 1.2 看仿真里的行走

生成视频需要系统里有 `ffmpeg`：

```bash
.venv/bin/python sim/play.py sim/policy/niuniu_walk_base.pt --video sim/video/walk.mp4
```

逐帧打印一台机器人的关节角、触地和姿态：

```bash
.venv/bin/python sim/play.py sim/policy/niuniu_walk_base.pt --gait --vx=0.12 --wz=0 --rows 60
```

## 1.3 没有机器人时试手机网页

模拟一块板子，浏览器打开它打印的地址就行：

```bash
python3 tools/niuniu_web_mock.py
```

加 `--lan` 可以让同一个 WiFi 里的手机打开。模拟板子按固件的规则站立、行走、超时和拒绝。

## 1.4 串口

主控板用 ESP32-S3 的原生 USB：macOS 上是 `/dev/cu.usbmodem*`，Linux 上是 `/dev/ttyACM*`（用户要在 `dialout` 组里）。`tools/niuniu.py` 会自动找；电脑上有多个这样的设备时用 `--port` 指定。
