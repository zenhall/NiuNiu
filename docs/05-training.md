# 5. 训练

不训练也能复刻：上机用的策略已经编译在固件里。改了腿长、重量、舵机，或者想要别的步态时再看这一章。

## 5.1 方法

- **仿真**：MuJoCo 的 `rollout`，1024 台机器人在 CPU 上多线程并行，物理步长 2 ms，控制 50 Hz。
- **算法**：PPO（[`sim/train.py`](../sim/train.py)，一个文件）。actor 是 29→128→128→6 的 MLP；critic 另外能看到真实速度等仿真里才有的量。
- **输入 29 维**：陀螺仪 3、重力方向 3、指令 3、关节角 6、关节速度 6、上一帧动作 6、步态时钟 2。
- **输出**：6 个关节目标，乘 0.5 rad。
- **步态参考**：四拍行走，抬脚顺序 右前 → 左后 → 左前 → 右后。指令越快步幅越大（±12° 到 ±34°），步频也越高（0.5–0.95 Hz），每次摆动固定约 0.37 秒，这是按 EM-2030 的速度定的。奖励只是松散地跟随这个参考，主要还是看速度跟得准不准。
- **左右对称**：训练时加一项镜像损失，左右腿的动作范围差不到 2°。
- **随机化**：质量 ±15%、质心、舵机强弱、摩擦、IMU 噪声和安装误差 ±3°、关节零位误差 ±2°、动作延迟 10–30 ms、随机推搡；30% 的回合从固件的站立姿态开始。

环境、奖励和随机化都在 [`sim/env.py`](../sim/env.py)，权重在文件开头的 `G` 和 `W` 两个字典里，命令行用 `--set` 改。

## 5.2 从现有策略继续训（最常用）

```bash
.venv/bin/python sim/train.py --name my_walk --iters 1000 --resume sim/policy/niuniu_walk_base.pt --std 0.3 --std_min 0.12
```

`--resume` 会继承检查点里的环境和奖励设置，`--set` 再覆盖在上面，例如把指令上限提高到 0.22 m/s：

```bash
.venv/bin/python sim/train.py --name my_fast --iters 1000 --resume sim/policy/niuniu_walk_base.pt --std 0.3 --std_min 0.12 --set G.vx=0,0.22
```

检查点还会带着步态时钟里的腿长 `G.leg`。仓库里的策略是用 110 mm 的腿训练的（当时模型里的腿不对），实物和现在的模型是 83 mm，所以走得比指令慢。想让它跟上指令，继续训练时加上 `G.leg=0.083`，步幅和步频就按真实的腿长算（还没有试过训练效果）：

```bash
.venv/bin/python sim/train.py --name my_leg83 --iters 1000 --resume sim/policy/niuniu_walk_base.pt --std 0.3 --std_min 0.12 --set G.leg=0.083
```

Apple M4 上 1000 次迭代约 11–18 分钟，不需要显卡。检查点每 200 次迭代存一个，在 `sim/runs/<name>/policy_<N>.pt`，日志在同一个文件夹的 `train.log`。

## 5.3 从零开始

现在的策略是五段接起来的，每段从上一段的最后一个检查点继续：

| 段 | 起点 | 加了什么 |
| --- | --- | --- |
| r2 | 随机初始化 | 基本的行走 |
| r3 | r2 | 前进奖励、抬脚高度、后退 |
| r4 | r3 | 少用腰，转弯时放松步态参考 |
| r5 | r4 | 步频随速度变。结果是 `policy/niuniu_walk.pt` |
| b1 | r5 | IMU 安装误差、零位误差、10–30 ms 延迟、从站立起步。结果是 `policy/niuniu_walk_base.pt` |

```bash
.venv/bin/python sim/train.py --name r2 --iters 1000 --set W.tilt=-4
```

```bash
.venv/bin/python sim/train.py --name r3 --iters 800 --resume sim/runs/r2/policy_1000.pt --std 0.3 --std_min 0.12 --set W.prog_w=3 W.clear=2 W.clear_h=0.012 G.B=0.15 G.back=true
```

```bash
.venv/bin/python sim/train.py --name r4 --iters 800 --resume sim/runs/r3/policy_800.pt --std 0.3 --std_min 0.12 --set W.waist=-0.1 W.waist_lim=0.5 W.imit_turn=0.3
```

```bash
.venv/bin/python sim/train.py --name r5 --iters 1000 --resume sim/runs/r4/policy_800.pt --std 0.3 --std_min 0.12 --set G.cadence=true
```

```bash
.venv/bin/python sim/train.py --name b1 --iters 1000 --resume sim/runs/r5/policy_1000.pt --std 0.3 --std_min 0.12 --set G.hold_p=0.3 G.still_p=0.2
```

这是当时用的参数。之后代码改过：五段训练时腿长都是 110 mm；r2–r5 的 IMU 在前半身，延迟实际只有 10–20 ms。现在的代码从第一段起就是 83 mm 的腿和最终的设置。所以照着跑能得到同类的步态，不会和仓库里的策略逐位相同；整条链没有用现在的代码重跑过。

## 5.4 评估

统计表：256 台随机化的机器人，每个指令 10 秒，分有推搡和没有推搡，约 1–2 分钟：

```bash
.venv/bin/python sim/play.py sim/runs/my_walk/policy_1000.pt --stats --md sim/results/stats_my_walk.md
```

和 [`sim/results/stats_niuniu_walk_base.md`](../sim/results/stats_niuniu_walk_base.md) 逐列比较：实际速度、摔倒数、抬脚高度（swing clearance）、力矩和关节峰值速度。力矩和速度贴近舵机上限的策略，上机会跟不上。

视频：

```bash
.venv/bin/python sim/play.py sim/runs/my_walk/policy_1000.pt --video sim/video/my_walk.mp4
```

## 5.5 装进固件

导出权重和测试向量：

```bash
.venv/bin/python sim/onboard/export.py sim/runs/my_walk/policy_1000.pt --name my_walk
```

```bash
.venv/bin/python -I sim/onboard/check_vectors.py sim/onboard/my_walk
```

写进固件源码，再跑一遍本机测试，确认 C++ 的推理和 Python 一致：

```bash
.venv/bin/python -I firmware/tools/gen_policy.py sim/onboard/my_walk
```

```bash
bash firmware/test/run_native.sh
```

然后编译和更新（[第 2 章](02-firmware.md)）。烧好后 `status` 里的 `policy=` 应该是导出时打印的新 id。第一次上机从 [第 4 章](04-run-robot.md) 的悬空站立重新开始。

观测、时钟、归一化和动作的精确定义见 [sim/onboard/README.md](../sim/onboard/README.md)。

## 5.6 改了机器人

改了 STL、腿长或重量后先重新生成模型，见 [model/README.md](../model/README.md)，再训练。

## 5.7 踢球

踢球没有训练，是九个参数的关键帧，由 [`sim/kick.py`](../sim/kick.py) 在仿真里搜索出来。检查现有参数：

```bash
.venv/bin/python sim/kick.py check
```

重新搜索用 `search`，会改写 `sim/results/kick_params.json`；固件里的默认值在 `firmware/src/niu_config.h` 的 `kKickDefault`，要自己抄过去，再用 `kick.py vectors` 重新生成本机测试用的向量。
