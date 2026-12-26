# NiuNiu

<table>
  <tr>
    <td align="center" width="50%"><img src="docs/images/niuniu.jpg" alt="NiuNiu 实物" width="380"><br>实物（卸力时腰会塌下去）</td>
    <td align="center" width="50%"><img src="docs/images/niuniu-sim.jpg" alt="NiuNiu 仿真模型" width="380"><br>仿真模型</td>
  </tr>
  <tr>
    <td align="center" colspan="2"><img src="docs/images/walk-sim.gif" alt="NiuNiu 在仿真里行走" width="380"><br>行走策略（MuJoCo 仿真）</td>
  </tr>
</table>

**六个舵机的强化学习小四足。** 四条腿各一个关节，腰部两个关节，走路时一扭一扭。行走策略用电脑的 CPU 就能训练，不需要显卡，训练好以后直接在机器人身上的 ESP32-S3 里跑，用手机网页遥控。

NiuNiu 和双足小鸭子 [OpenOstr](https://github.com/zenhall/OpenOstr) 用同样的舵机和主控板，结构和装配简单得多：打印件只有 4 种 7 个，舵机从 15 个减到 6 个。

## 参数

| | |
| --- | --- |
| 关节 | 6：腰偏航、腰俯仰、四条腿的髋关节各 1（腿是直的，没有膝盖） |
| 尺寸 | 前后髋轴距 140 mm，腿长 83 mm（髋轴到脚球中心），站立时髋轴离地 87 mm |
| 重量 | 约 220 g（按 CAD 体积和器件标称重量算的，没有称过整机） |
| 舵机 | EM-2030 × 6，7.4 V，TTL 总线 1 Mbps，P 8000 / D 600 |
| 主控 | [ostrbot-controller-v1](hardware/controller-board/README.md)：ESP32-S3、LSM6DSV16X，竖着装在腰部十字件上 |
| 控制 | 50 Hz。输入 IMU、关节角和速度、上一帧动作、速度指令、步态时钟（29 维），输出 6 个关节目标；网络 29→128→128→6，板上推理约 0.56 ms |
| 训练 | 约 2.3 万到 3.8 万步/秒（Apple M4，纯 CPU），1000 次迭代 11 到 16 分钟 |

## 现在能做什么

| 动作 | 仿真（256 台随机化机器人，每个指令 10 s） | 实机 |
| --- | --- | --- |
| 前进 | 指令 0.04–0.18 m/s 走到 0.024–0.126 m/s；不推不摔，随机推搡下 0–1 台摔倒 | 指令 0.06–0.22 m/s 各走 5 s，没有触发保护；地面实际速度没测 |
| 边走边转 | 指令 ±0.4 rad/s 转到约 ±0.23 rad/s | 左转指令 0.4 转到约 0.22 rad/s；右转没有专门测 |
| 原地转 | 只有约 ±0.13 rad/s，没学好 | 没有专门测 |
| 后退 | 约 0.04 m/s，脚几乎不离地，是蹭着走 | 没有专门测 |
| 踢球（左前腿） | 200 台都踢到乒乓球，没有摔倒；方向散布（标准差）12–14° | 悬空和落地空踢正常，带球的没有记录 |

踢球是编好的关键帧动作，没有训练。前进、转弯、站立用同一个策略 [`niuniu_walk_base`](sim/onboard/README.md)。

## 复刻步骤

| 步骤 | 做什么 | 文档 |
| --- | --- | --- |
| 0 | 采购 | [hardware/README.md](hardware/README.md) |
| 1 | 打印结构件 | [mechanical/README.md](mechanical/README.md) |
| 2 | 装软件环境 | [docs/01-software-setup.md](docs/01-software-setup.md) |
| 3 | 烧固件 | [docs/02-firmware.md](docs/02-firmware.md) |
| 4 | 写舵机 ID、装配、标定 | [docs/03-assembly-calibration.md](docs/03-assembly-calibration.md) |
| 5 | 悬空站立 → 落地 → 行走 → 手机遥控 | [docs/04-run-robot.md](docs/04-run-robot.md) |
| 6 | （可选）训练自己的步态 | [docs/05-training.md](docs/05-training.md) |

没有硬件也可以先玩仿真。装环境：

```bash
bash scripts/setup_host.sh
```

生成一段行走视频（需要 `ffmpeg`）：

```bash
.venv/bin/python sim/play.py sim/policy/niuniu_walk_base.pt --video sim/video/walk.mp4
```

## 目录

```
NiuNiu/
├── hardware/      BOM、接线、主控板原理图和 layout
├── mechanical/    打印件 STL
├── model/         MuJoCo 模型 niuniu.xml，由 STL 生成的脚本；坐标和关节约定
├── sim/           训练环境、训练、评估、踢球动作；policy/ 是训练好的策略，onboard/ 是给固件的导出
├── firmware/      ESP32-S3 固件（PlatformIO）和不需要板子的本机测试
├── tools/         电脑端工具 niuniu.py（USB 或 WiFi）、日志分析、手机网页的模拟板子
├── scripts/       环境安装
└── docs/          复刻文档
```

## 已知问题

- 走得比指令慢：仿真里实际速度是指令的 60%–76%。策略是用 110 mm 的腿训练的，后来才把模型改成实物的 83 mm，策略还没有重新训练。
- 直行会慢慢向左偏，约 0.06–0.07 rad/s，原因没查。
- 指令 0.22 m/s 时前腿估算的力矩峰值约 0.19 N·m，已经贴近舵机离合器打滑的 0.2 N·m。想明显更快要重新训练。
- 仿真没有建模舵机死区、齿轮间隙和结构弹性。

## 许可证

- 代码和训练好的策略：MIT（[LICENSE](LICENSE)）
- 硬件与结构（STL、电路、BOM、模型）：CC BY-NC-SA 4.0（[LICENSE-HARDWARE.md](LICENSE-HARDWARE.md)）

来源和第三方说明见 [NOTICE.md](NOTICE.md)。

## 致谢

- [Felis](https://frank-zy-dou.github.io/blog/felis)（MIT CSAIL）：构型和行走时的迈步顺序
- [MuJoCo](https://github.com/google-deepmind/mujoco)
