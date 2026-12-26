# 2. 编译和烧录固件

固件在 `firmware/`（PlatformIO，Arduino-ESP32 2.0.14）。行走策略已经编译在里面，零点、方向、IMU 安装方向这些每台机器人不同的数据都在标定时写进板子的 NVS，**不用改代码，重新烧录也不会丢**。

命令、安全规则和参数的完整说明见 [firmware/README.md](../firmware/README.md)。

## 2.1 编译

```bash
.venv/bin/pio run -d firmware
```

第一次编译会自动下载 ESP32 工具链，需要几分钟和 1 GB 以上的磁盘空间。

## 2.2 第一次烧录（USB）

只插 USB，**不接电池，不接舵机**：

```bash
.venv/bin/pio run -d firmware -t upload
```

空板会反复重启，USB 口时有时无。烧不上就重试，或者按住 BOOT、点一下 RST、松开 BOOT，再执行一次；烧完点一下 RST。

## 2.3 确认板子正常

```bash
.venv/bin/python tools/niuniu.py status
```

应该看到：

- `policy=7a759462:niuniu_walk_base`；
- `imu=ok`；静止 1 秒后 `bias=ok`；
- `period_mean_us` 约 20000；
- `present=0x00`：还没接舵机；
- `calib_missing` 列出了还没做的标定。

## 2.4 之后的更新（WiFi）

配好 WiFi 以后（[docs/04 §4.4](04-run-robot.md#44-wifi-和手机遥控)）可以无线更新，只在舵机卸力时接受：

```bash
.venv/bin/python tools/niuniu.py --wifi ota --yes
```

默认传刚编译出来的 `firmware/.pio/build/niuniu_ostr/firmware.bin`。新固件启动后 IMU 正常工作约 5 秒才算数，否则 60 秒后回到旧固件。改了分区表时必须走 USB。
