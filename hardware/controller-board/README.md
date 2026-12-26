# 主控板 ostrbot-controller-v1

和 [OpenOstr](https://github.com/zenhall/OpenOstr/tree/main/hardware/controller-board) 用的是同一块板：50.8 × 43.2 mm，4 层，约 14 g。这里放原理图和正反面 layout；逐层铜皮和丝印图在 OpenOstr 的同名目录里。

| 文件 | 内容 |
| --- | --- |
| [schematic.pdf](schematic.pdf)、[schematic.png](schematic.png) | 原理图，A2 一页，带器件型号、数值和注释 |
| [layout/top.png](layout/top.png)、[layout/bottom.png](layout/bottom.png) | 正面、背面（背面是从板子下方看） |

> 图上有几处新旧两版注释叠在一起。以本页文字为准：舵机口 4 个，H1 是 UART0，H2 是 I²C。

![原理图](schematic.png)

![正面](layout/top.png)

## 1. 框图

```
XT30 公座 (2S, 6.0–8.4 V) ── VBAT ─┬─ 470 µF + TVS ── 4× MX1.25-3P 舵机口（2 脚 VBAT）
                                   ├─ 100k/33k 分压 ── GPIO1，电池电压
                                   └─ TPS563201 降压 → 5 V ─ 肖特基 ─┐
USB-C (VBUS) ─────────────────────────────────────── 肖特基 ─┴─ VSYS
                                                                 └─ AMS1117-3.3 → 3V3
3V3 → ESP32-S3-WROOM-1-N16R8、LSM6DSV16X、总线换向电路（74LVC2G241）
```

- 舵机电流从 XT30 直接到舵机口，不经过稳压或开关。
- 只插 USB、不接电池时，模组和 IMU 照常工作（可以烧录、看 IMU），舵机不上电。
- USB 是 ESP32-S3 的原生 USB，电脑上的串口名是 `/dev/cu.usbmodem*`（macOS）或 `/dev/ttyACM*`（Linux）。

## 2. 引脚

固件里的定义在 [`firmware/src/main.cpp`](../../firmware/src/main.cpp) 开头。

| ESP32-S3 | 用途 |
| --- | --- |
| GPIO17 / 18 | 舵机总线 TX / RX → 换向电路，1 Mbps |
| GPIO39 / 40 / 41 / 42 | IMU SPI SCK / MOSI / MISO / CS |
| GPIO1 | 电池电压采样，VBAT × 33/133 |
| GPIO2 | 状态 LED：舵机上力时常亮，卸力时闪烁 |
| GPIO19 / 20 | USB D− / D+（原生 USB） |
| GPIO0、EN | BOOT 键、RST 键 |
| GPIO21 | IMU INT1，固件没有用到 |
| GPIO16 | 总线方向，默认不用（贴 R19、不贴 R18 时才用） |
| GPIO43 / 44 | H1 排针：UART0（GND TX RX 3V3） |
| GPIO8 / 9 | H2 排针：I²C（GND 3V3 SCL SDA），备用 |

N16R8 的八线 PSRAM 占用 GPIO35–37，这些脚不引出。

OpenOstr 的另一种做法是用 ESP32-S3-DevKitC-1 N16R8、URT-2 和 LSM6DSV16X 模块按同样的 GPIO 拼出这套电路。这种做法没有在 NiuNiu 上试过：固件要走开发板的原生 USB 口，模块在十字件上怎么固定也要自己设计。

## 3. 舵机口线序（v1 的已知问题）

正面朝上、舵机口开口朝向自己时：**右边 1 脚 GND，中间 2 脚 VBAT，左边 3 脚信号**，四个口都一样。

**v1 的 1、3 脚和 EM-2030 自带舵机线是反的。** 原线直接插上时，舵机的 GND 落在总线脚上，总线被拉低，所有舵机都不应答。电源在中间，不会接反，不会烧。两种处理：

- 用 v1 这一版：把插到板上的那几根舵机线一端的 1、3 号端子对调。
- 改版：把 J3–J6 的 1、3 脚网络对调，就能直接用原线。

## 4. 空板第一次上电

flash 是空的，芯片大约每 2.8 s 复位一次，USB 口每次会消失约 0.2 s。烧录工具碰上复位会报错，重试即可；或者按住 BOOT 点一下 RST，进下载模式再烧。

## 5. 许可证

CC BY-NC-SA 4.0，见 [LICENSE-HARDWARE.md](../../LICENSE-HARDWARE.md)。
