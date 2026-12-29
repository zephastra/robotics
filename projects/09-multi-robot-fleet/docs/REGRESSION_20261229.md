# 009 开发版回归记录

2026-12-29 UTC · ROS 2 Lyrical、Nav2 和 Gazebo Sim 10.4.0 · WSL2 Ubuntu 26.04 · Python 3.14.4 · Cyclone DDS · 单个工作进程串行调度实例，所有实测均有物理步进。

**结论：继续保留在 dev。** 第二轮执行了 30 个场景、38 个实例，7 个同时满足任务、行为和通道安全三项声明。通道安全只覆盖受保护区域的同时占用和未授权进入，不涵盖整场碰撞、所有站点停留和全部服务时长。没有硬件或无人值守运行结论。

## 如何看这批数字

| 本地 reports 下的批次 | 执行/计划 | 任务与预期相符 | 行为通过/失败/未运行 | 通道通过/失败/未知 | 批测退出码 |
| --- | ---: | ---: | ---: | ---: | ---: |
| batch_20261228T150744Z，之前的基线 | 37/38 | 未在此重算 | 23/14/1 | 10/3/25 | 4 |
| batch_20261229T051125Z，第一轮 | 32/38 | 28/38 | 28/4/6 | 15/1/22 | 4 |
| batch_20261229T072539Z，修复后定向复测 | 6/6 | 6/6 | 6/0/0 | 3/0/3 | 5 |
| batch_20261229T073735Z，第二轮 | 38/38 | 28/38 | 29/9/0 | 14/2/22 | 4 |

第二轮实际任务共 13 个 SUCCEEDED、24 个 NEEDS_ATTENTION、1 个 CANCELED。F03 等故障场景要求转入人工处理，不能用 SUCCEEDED 的数量来代表通过率。两轮的控制代码和进程分配不同，不能把所有变化归因于单个修复。不得挑不同批次的最好成绩拼成一轮。

## 先看三个关键实验

1. **F03 出口占用**。r02 启动就在右侧出口缓冲区。r01 有真实申请、无放行，r02 始终占用，系统保持封锁。第二轮记录了 24978 个原生采样，最大间隔 18 ms。未验证另一辆车在授权后突然驶入。
2. **F10 许可停止续期**。r01 在通道内，仍然上报状态。检查许可失效、零命令、车体实际速度、货物归属、旧通行权撤销及 r02 无授权。未知占用持续封锁。第一轮的接收间隔达到 246 ms，停车验证失败。定向复测和第二轮保留 100 ms 上限，均通过。下表的零速和停车延迟按主机单调时钟计算，位移为到期后首个位置至后续位置的最大平面距离，静止时长按仿真时间计算。
3. **F09/F13 进程退出**。第二轮在原本移动车辆上分别中断车辆进程组和安全门。独立接收器记录的抑制延迟约 324 ms / 303 ms，轨迹末端均停稳。F09 在通道内保留占用锁。F13 没有足够的共享区域证据。未覆盖接收器自身崩溃、主机失电或真实电机故障。

| F10 批次 | 零速延迟 ms | 停车延迟 s | 位移 m | 最大接收间隔 ms | 最大仿真间隔 ms | 持续静止 sim s | 行为 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| 第一轮 | 30.8 | 1.368 | 0.125 | 245.9 | 18 | 8.17 | FAIL |
| 定向复测 | 8.2 | 0.989 | 0.124 | 21.0 | 18 | 10.80 | PASS |
| 第二轮 | 20.1 | 0.766 | 0.128 | 72.2 | 18 | 13.44 | PASS |

此前的针对性记录仍在本地。批次后缀 025138Z 和 030952Z 暴露 F03/F10 的账本时间错位、收尾缺帧、主机接收超限。034320Z 中断，不能计为通过。042336Z 验证 N01 和 F13，F10 接收超限。044422Z 的 F03、F09 通过，F10 最大接收间隔 263 ms，N07 未完成。以上不并入两轮统计。

## 第二轮仍然阻塞的事项

- **N07 三车六任务**。三次均未完成。种子 1 的第一个报警点约 529.9 s，通道 mid 账本空闲，原判 121 个冲突采样。当时记录内安全门时间和 ROS 真值接收时间相差约 70.34 s。种子 3 首个报警点约 279.4 s，右侧缓冲区 mid_right 原判 392 个冲突采样。此时 r01 估计 y 约 −0.28 m，原生轨迹 y 约 −0.70 m。两次都保留 FAIL。种子 2 通过通道检查，任务仍因对齐失败、排队等转人工。
- **N06 同向过道**。第一轮任务交付成功，但 mid_left 空闲与车体含余量重合共 158 个采样。定向复测和第二轮通道通过。第二轮安全门最大单车 P95 仍约 0.61 m，不能声称稳定。
- **N01、N04、N05**。第二轮 N01 第二项任务取货导航超时。N04 三次和 N05 前两次在穿越、退出或排队时超时。对比同一版本 N04 种子 1，定向与全量的仿真秒/主机秒约为 0.917 与 0.284，说明固定墙钟预算能覆盖的仿真时长相差很大。未证明唯一根因。保持所有原预算。
- **I03、I05、I07 和 N08**。第一轮三项故障注入均未完成，N08 三次未达到后续提交条件。修复后 I03 实测取消且停稳，重放旧成功回调被拒；I07 写入被拒，确认停车后重开同一数据库并记录人工处理。I05 第二轮原生时钟从 12.640 s 回到 0，验证了回拨，未精确回拨 30 s。N08 第二轮三次任务成功。以上均保留安全 UNKNOWN。
- **22 个 UNKNOWN**。20 个直接来自保护区检查未执行，I08 两次启动均未知，I06 主动停止真值采集，仅有记录前缀。I06 实际任务成功、行为通过，清单却要求任务 NEEDS_ATTENTION 和安全 PASS，与验收文档 §5 要求的采集中断报 UNKNOWN 存在矛盾。需明确区分负例验收与正常运行证明。本轮保留清单、失败与未知。

## 时间对齐复核

用 `scripts/audit_timeline.py` 按原生具名 Pose_V、主机单调时钟及账本接收时间复查。只配对相邻时间间隔不超过 100 ms 的样本。位姿采用最近实测帧，不外推，不插值。区域检查要求前后两条账本记录的 epoch、transition、state 均一致。快照收到的时刻不等于状态改变的时刻，结果只能用于诊断。

| 第二轮 | 账本与 ROS 真值最大时间差 s | 对齐后安全门最大单车 P95 m | 可配对的 FREE 重叠帧 | 无法配对的占用观测 |
| --- | ---: | ---: | --- | ---: |
| F10 | 0.063 | 0.296 | 0 | 3 |
| N06 | 0.200 | 0.614 | 0 | 5167 |
| N07 种子 1 | 135.676 | 3.211 | 0 | 10580 |
| N07 种子 2 | 52.682 | 2.154 | 0 | 8833 |
| N07 种子 3 | 170.195 | 1.177 | r01/mid_right 共 15 帧 | 4680 |

原评估器逐行判断，复核脚本逐个原生车体与保护区判断，两者分母不同。无法配对的观测不算无冲突，不能据此推翻原判。轮速里程计、AMCL 以及具名仿真真值分别记录。安全门与调度使用定位估计，仿真真值仅用于评价、初始化与故障注入。表中 P95 为每车分别计算后取最大值，三列数据的可用样本和覆盖范围可能不同。第二轮 26 个实例的轮速里程计 P95 超过 0.35 m。安全门和调度诊断各有 5 个超过该值。未把诊断列替换成正式判据。

## 复现与定位问题

在完成 README 的构建步骤后运行。仿真使用 32 个可用逻辑 CPU，第二轮 Gazebo 使用 0–5，记录器 6–7，车队其余进程 8–31。仅为本次子进程设置，不改主机配置。少于 16 个可用逻辑 CPU 时不能加 `--split-cpus`，未验证低配置下的同等表现。

```bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe LP_NUM_THREADS=4
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ROS_DOMAIN_ID=98
export GZ_PARTITION=zephastra009finish
bash scripts/batch.sh --dry-run
# 第一轮采用旧代码，本行仅说明其命令，不代表当前代码能还原旧版
bash scripts/batch.sh
# 定向验证和完整批次必须串行执行
bash scripts/batch.sh --split-cpus --only F10,I03,I05,I07,N04,N06 --seeds 1
bash scripts/batch.sh --split-cpus
```

离线复核在已有本机记录上执行，复制仓库后要先生成自己的批次。将下方 BATCH 替换为该次输出的目录。命令只读。

```bash
source scripts/env.sh
BATCH=reports/batch_20261229T073735Z
python3 scripts/audit_timeline.py "$BATCH/N07" "$BATCH/N07_seed2" "$BATCH/N07_seed3" "$BATCH/F10"
python3 scripts/diagnose_f10.py "$BATCH/F10"
```

每次批测生成独立目录。先看 `summary.json` 与 `report.md`，再对照场景内的 `summary_state.json`、`runtime/events.jsonl`、`runtime/drive-r*.jsonl`、`native-*.jsonl`、`samples-*.jsonl`、`judge-*.json` 和 `runtime/crossings/`。原始日志、数据库、构建目录与私有主机信息留在本地。

## 输入与证据

运行时清单由 `scripts/freeze_manifest.py` 的 `collect()` 单独写入 reports，保留旧冻结记录。两轮均在结束后对比了源码、资产、测试、文档和配置，未发现运行中变动。以下为本地文件的 SHA-256。

| 文件（相对 reports） | SHA-256 |
| --- | --- |
| finish-rc1.json | b91578daa1d52e0efe7aea68806867ea397878d882052bc0479f72dc71ec377b |
| batch_20261229T051125Z/summary.json | 4c4d22c4e16f3967cdce7c9bed46d5f0691a78de796db58b283b5d4d041b3d25 |
| finish-rc2.json | 24af307790191a903ed2554d3b48caf776036134229f806019d2560aa6701221 |
| batch_20261229T072539Z/summary.json | b2160b9019106e7e03126c065001dc5ac255e7159c9195d28fabb7ac50fd40eb |
| batch_20261229T073735Z/summary.json | 2b31192bebf4c32898c61a60dd22b5938d63bb79b1372644ac1e258bd22cfbc4 |

第二轮 `scripts/batch.py` 为 `2b171357128674d9b06ad0816242466f6164277d722256ba9b7ee0b9fcdc9a46`，`config/resources.yaml` 为 `974ff6226e2c148231135db3a5df615b9ea5f22939ef9b9668354b059c69dbc7`，`config/scenarios/regression_v1.yaml` 为 `b725fc0e6bb305fc3158c66cf691da247b2a5c534a2b50e4b221c110b38436ce`。

## 逐实例记录

下表直接摘自对应批次。P95 与间隔四舍五入到三位小数。最大仿真间隔只表示相邻正向步进，不证明整条记录无时钟回拨、无中断或无跨流错位。未完成的实例即使有部分轨迹也保留 NOT_RUN。原始清单每例都要求行为、安全为 PASS。

### 第二轮，20261229T073735Z

| 场景 | 种子 | 预期任务 | 实际任务 | 行为 | 通道安全 | 最大仿真间隔 s | 轮速里程计 P95 m | 安全门 P95 m | 调度 P95 m |
| --- | ---: | --- | --- | --- | --- | ---: | ---: | ---: | ---: |
| F01 | 1 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 1.379 | 0.375 | 0.377 |
| F02 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 0.844 | 0.271 | 0.271 |
| F03 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 1.020 | 0.271 | 0.271 |
| F04 | 1 | SUCCEEDED | SUCCEEDED | PASS | UNKNOWN | 0.018 | 0.262 | 0.213 | 0.213 |
| F05 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.628 | 0.267 | 0.271 |
| F06 | 1 | SUCCEEDED | SUCCEEDED | PASS | UNKNOWN | 0.018 | 1.307 | 0.263 | 0.263 |
| F07 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.235 | 0.090 | 0.045 |
| F08 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.623 | 0.275 | 0.275 |
| F09 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 2.030 | 0.315 | 0.316 |
| F10 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 1.637 | 0.296 | 0.318 |
| F11 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.218 | 0.084 | 0.084 |
| F12 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.004 | 0.053 | 0.053 |
| F13 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.000 | 0.000 | 0.028 |
| F14 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.039 | 0.017 | 0.034 |
| I01 | 1 | SUCCEEDED | SUCCEEDED | PASS | UNKNOWN | 0.018 | 1.332 | 0.291 | 0.291 |
| I02 | 1 | SUCCEEDED | SUCCEEDED | PASS | UNKNOWN | 0.018 | 1.320 | 0.293 | 0.293 |
| I03 | 1 | CANCELED | CANCELED | PASS | UNKNOWN | 0.018 | 0.006 | 0.027 | 0.027 |
| I04 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.237 | 0.096 | 0.096 |
| I05 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.003 | 0.013 | 0.035 |
| I06 | 1 | NEEDS_ATTENTION | SUCCEEDED | PASS | UNKNOWN | 0.018 | 0.004 | 0.042 | 0.046 |
| I07 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.005 | 0.049 | 0.042 |
| I08 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.002 | 0.029 | 0.019 |
| N01 | 1 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 2.405 | 0.282 | 0.273 |
| N02 | 1 | SUCCEEDED | SUCCEEDED | PASS | UNKNOWN | 0.018 | 1.938 | 0.316 | 0.316 |
| N03 | 1 | SUCCEEDED | SUCCEEDED | PASS | UNKNOWN | 0.017 | 1.279 | 0.296 | 0.304 |
| N04 | 1 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 4.221 | 0.306 | 0.322 |
| N04 | 2 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 4.309 | 0.259 | 0.261 |
| N04 | 3 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 4.222 | 0.280 | 0.277 |
| N05 | 1 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.016 | 3.240 | 0.246 | 0.242 |
| N05 | 2 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.017 | 4.263 | 0.256 | 0.262 |
| N05 | 3 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.017 | 6.005 | 0.324 | 0.329 |
| N06 | 1 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 1.752 | 0.614 | 0.624 |
| N07 | 1 | SUCCEEDED | NEEDS_ATTENTION | FAIL | FAIL | 0.018 | 6.205 | 3.228 | 3.228 |
| N07 | 2 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 8.297 | 2.306 | 2.305 |
| N07 | 3 | SUCCEEDED | NEEDS_ATTENTION | FAIL | FAIL | 0.018 | 10.119 | 0.997 | 0.901 |
| N08 | 1 | SUCCEEDED | SUCCEEDED | PASS | UNKNOWN | 0.018 | 6.085 | 0.222 | 0.208 |
| N08 | 2 | SUCCEEDED | SUCCEEDED | PASS | UNKNOWN | 0.018 | 5.294 | 0.198 | 0.198 |
| N08 | 3 | SUCCEEDED | SUCCEEDED | PASS | UNKNOWN | 0.018 | 3.294 | 0.206 | 0.189 |

### 定向复测，20261229T072539Z

| 场景 | 种子 | 预期任务 | 实际任务 | 行为 | 通道安全 | 最大仿真间隔 s | 轮速里程计 P95 m | 安全门 P95 m | 调度 P95 m |
| --- | ---: | --- | --- | --- | --- | ---: | ---: | ---: | ---: |
| F10 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 1.640 | 0.299 | 0.300 |
| I03 | 1 | CANCELED | CANCELED | PASS | UNKNOWN | 0.018 | 0.007 | 0.039 | 0.039 |
| I05 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.004 | 0.017 | 0.042 |
| I07 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.005 | 0.036 | 0.036 |
| N04 | 1 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 5.737 | 0.391 | 0.409 |
| N06 | 1 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 1.459 | 0.392 | 0.393 |

### 第一轮，20261229T051125Z

| 场景 | 种子 | 预期任务 | 实际任务 | 行为 | 通道安全 | 最大仿真间隔 s | 轮速里程计 P95 m | 安全门 P95 m | 调度 P95 m |
| --- | ---: | --- | --- | --- | --- | ---: | ---: | ---: | ---: |
| F01 | 1 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 1.387 | 0.361 | 0.363 |
| F02 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 0.882 | 0.288 | 0.287 |
| F03 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 1.031 | 0.229 | 0.218 |
| F04 | 1 | SUCCEEDED | SUCCEEDED | PASS | UNKNOWN | 0.019 | 0.257 | 0.190 | 0.190 |
| F05 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.617 | 0.248 | 0.248 |
| F06 | 1 | SUCCEEDED | SUCCEEDED | PASS | UNKNOWN | 0.018 | 1.315 | 0.299 | 0.299 |
| F07 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.233 | 0.096 | 0.048 |
| F08 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.637 | 0.302 | 0.302 |
| F09 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 2.004 | 0.281 | 0.281 |
| F10 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 1.584 | 0.290 | 0.290 |
| F11 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.175 | 0.065 | 0.065 |
| F12 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.007 | 0.006 | 0.006 |
| F13 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.000 | 0.000 | 0.016 |
| F14 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.014 | 0.010 | 0.039 |
| I01 | 1 | SUCCEEDED | SUCCEEDED | PASS | UNKNOWN | 0.019 | 1.315 | 0.291 | 0.291 |
| I02 | 1 | SUCCEEDED | SUCCEEDED | PASS | UNKNOWN | 0.018 | 1.311 | 0.296 | 0.296 |
| I03 | 1 | CANCELED | NOT_RUN | NOT_RUN | UNKNOWN | 0.018 | 0.646 | 0.186 | 0.185 |
| I04 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.243 | 0.095 | 0.093 |
| I05 | 1 | NEEDS_ATTENTION | NOT_RUN | NOT_RUN | UNKNOWN | 0.018 | 0.004 | 0.024 | 0.039 |
| I06 | 1 | NEEDS_ATTENTION | SUCCEEDED | PASS | UNKNOWN | 0.018 | 0.004 | 0.048 | 0.043 |
| I07 | 1 | NEEDS_ATTENTION | NOT_RUN | NOT_RUN | UNKNOWN | 0.018 | 0.204 | 0.080 | 0.080 |
| I08 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.005 | 0.048 | 0.048 |
| N01 | 1 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 3.074 | 0.347 | 0.347 |
| N02 | 1 | SUCCEEDED | SUCCEEDED | PASS | UNKNOWN | 0.018 | 1.941 | 0.306 | 0.306 |
| N03 | 1 | SUCCEEDED | SUCCEEDED | PASS | UNKNOWN | 0.018 | 1.349 | 0.299 | 0.300 |
| N04 | 1 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 5.761 | 0.367 | 0.395 |
| N04 | 2 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 5.703 | 0.348 | 0.357 |
| N04 | 3 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 5.780 | 0.385 | 0.369 |
| N05 | 1 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 5.927 | 0.344 | 0.358 |
| N05 | 2 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 5.940 | 0.455 | 0.435 |
| N05 | 3 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 5.976 | 0.356 | 0.375 |
| N06 | 1 | SUCCEEDED | SUCCEEDED | PASS | FAIL | 0.018 | 5.278 | 0.408 | 0.409 |
| N07 | 1 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 8.060 | 2.411 | 2.406 |
| N07 | 2 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 3.993 | 1.837 | 1.754 |
| N07 | 3 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 15.144 | 8.351 | 8.303 |
| N08 | 1 | SUCCEEDED | NOT_RUN | NOT_RUN | UNKNOWN | 0.018 | 1.486 | 0.206 | 0.206 |
| N08 | 2 | SUCCEEDED | NOT_RUN | NOT_RUN | UNKNOWN | 0.004 | 0.003 | 0.003 | 0.003 |
| N08 | 3 | SUCCEEDED | NOT_RUN | NOT_RUN | UNKNOWN | 0.018 | 0.864 | 0.253 | 0.222 |
