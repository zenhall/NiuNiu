# 许可证与第三方说明

| 内容 | 许可证 |
| --- | --- |
| 代码：`firmware/`、`sim/`、`tools/`、`scripts/`、`model/*.py` | MIT（`LICENSE`） |
| 训练好的策略：`sim/policy/`、`sim/onboard/*.json`、`firmware/src/niu_policy_data.*` | MIT（用本仓库的代码从零训练） |
| 硬件与结构：`hardware/`、`mechanical/`、`model/niuniu.xml`、`model/assets/` | CC BY-NC-SA 4.0（`LICENSE-HARDWARE.md`） |

## 来源

- **[OpenOstr](https://github.com/zenhall/OpenOstr)**（同一作者）：主控板 `ostrbot-controller-v1`、`firmware/src/drivers/` 里的舵机总线、IMU、姿态滤波和运行日志代码、舵机仿真参数，以及 `model/assets/` 里舵机、主控板、电池的网格。
- **[Felis](https://frank-zy-dou.github.io/blog/felis)**（MIT CSAIL，Zhiyang Dou 等）：NiuNiu 参考了它的构型（四条单关节直腿加两轴腰部，共 6 个电机）、观测的组成，以及行走时四条腿的摆动顺序。结构件、固件、训练代码和策略都是自己做的，本仓库不含 Felis 的代码、权重或数据。
- **MuJoCo**、**PyTorch**、**NumPy**、**Arduino-ESP32**、**PlatformIO**：作为依赖安装，许可证见各自项目。
