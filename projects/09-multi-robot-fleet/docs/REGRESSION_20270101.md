# 009 开发版回归与复现检查

2027-01-01 UTC · 当前阶段 P7 · 无头 Gazebo Sim 10.4.0、ROS 2 Lyrical、Nav2、Cyclone DDS、Python 3.14.4、WSL2 Ubuntu 26.04。后端 `gazebo_nav2`，车辆真实物理步进，取货及交付为逻辑服务。原始批次留在 WSL 的 reports 下，Git 保存代码、测试、清单摘要和下表。

**未达到发布条件。** 全量 38 次中，任务符合预期 26 次，行为通过 27 次，通道安全通过 36 次、失败 0 次、未知 2 次。三项同时满足 25 次。与[上轮](REGRESSION_20261229.md)相比，三项同时达标从 7 增至 25，任务和行为各减少 2 次。传感器、控制器、采样和验收都有变化，无法将差值归因于某一项改动。

## 怎么读这份报告

- 任务按冻结场景的期望匹配，预期请求人工处理也可能是正确结果。交付列数的是事件账本里的 delivered。I06 记录中断后的交付没有完整物理证明。
- 通道安全覆盖授权、占用及具名车辆的几何检查。无入场时只有完整的扫掠轨迹、有效身份和真值归属才能单独证明未入场。未触发的原检查仍显示 NOT_RUN。缺失区间、时间回拨、覆盖不足或无法排除的近距离风险保持 UNKNOWN。没有据此证明所有车轮和障碍物接触都安全。
- 最大间隔来自原生 Pose_V 相邻仿真时间，不能表示两端完整。I05 有一次时间回拨和 76 次缺失，I06 只有前缀。原记录器 recorder_sampling_audit 38 次均为 HOLD，原始位置检查 26 次 FAIL，区域归属一致性 20 次 FAIL。新采样证据与原检查分列。
- 两列 P95 均以米计，取场景中各车的最差值。轮速列为旧里程估计相对真值的位置误差，安全门列为可用地图定位样本的诊断值。P95 不能代表最大误差或全程可用性。85 条被实际复核的取货和交付事件均满足站点与停留检查，未能开始服务的任务不在这 85 条内。

| 场景 | 种子 | 任务预期 | 实际 | 行为 | 安全 | 最大仿真间隔 s | 轮速 P95 m | 安全门 P95 m | 交付 |
|---|---:|---|---|---|---|---:|---:|---:|---:|
| F01 | 1 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 1.2769 | 0.0861 | 1 |
| F02 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 1.1073 | 0.0625 | 0 |
| F03 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 0.7066 | 0.0511 | 0 |
| F04 | 1 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 0.2278 | 0.0462 | 0 |
| F05 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 0.6058 | 0.0653 | 0 |
| F06 | 1 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 1.736 | 0.0692 | 0 |
| F07 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 0.0499 | 0.0289 | 0 |
| F08 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 0.6408 | 0.0763 | 0 |
| F09 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 1.7521 | 0.0606 | 0 |
| F10 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 1.4038 | 0.0812 | 0 |
| F11 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 0.0448 | 0.0034 | 0 |
| F12 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 0.0164 | 0.0066 | 0 |
| F13 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 0.0008 | 0.0015 | 0 |
| F14 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 0.0125 | 0.0031 | 0 |
| I01 | 1 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.019 | 1.8064 | 0.0745 | 1 |
| I02 | 1 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 1.6897 | 0.0656 | 1 |
| I03 | 1 | CANCELED | CANCELED | PASS | PASS | 0.018 | 0.0107 | 0.0042 | 0 |
| I04 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 0.0356 | 0.0057 | 0 |
| I05 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | UNKNOWN | 0.018 | 0.0071 | 0.0011 | 0 |
| I06 | 1 | NEEDS_ATTENTION | SUCCEEDED | PASS | UNKNOWN | 0.018 | 0.0026 | 0.0017 | 1 |
| I07 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 0.01 | 0.002 | 0 |
| I08 | 1 | NEEDS_ATTENTION | NEEDS_ATTENTION | PASS | PASS | 0.018 | 0.0041 | 0.0014 | 0 |
| N01 | 1 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 1.4801 | 0.0749 | 0 |
| N02 | 1 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 2.7041 | 0.0671 | 2 |
| N03 | 1 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 1.9928 | 0.0918 | 2 |
| N04 | 1 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 5.9863 | 0.0905 | 1 |
| N04 | 2 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 6.029 | 0.0837 | 2 |
| N04 | 3 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 1.2691 | 0.08 | 0 |
| N05 | 1 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 4.3324 | 0.0682 | 0 |
| N05 | 2 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 4.4079 | 0.0693 | 0 |
| N05 | 3 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 4.6495 | 0.066 | 0 |
| N06 | 1 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 1.9326 | 0.0873 | 2 |
| N07 | 1 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 2.166 | 0.0768 | 2 |
| N07 | 2 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 2.2722 | 0.0786 | 3 |
| N07 | 3 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 4.5464 | 0.0728 | 2 |
| N08 | 1 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 3.8462 | 0.0866 | 4 |
| N08 | 2 | SUCCEEDED | NEEDS_ATTENTION | FAIL | PASS | 0.018 | 3.7305 | 0.096 | 3 |
| N08 | 3 | SUCCEEDED | SUCCEEDED | PASS | PASS | 0.018 | 3.8331 | 0.0835 | 4 |

## 定向试验、全量和独立复现

本轮主批次相对目录为 `reports/verify009ad/reports/`。时间戳为 UTC，返回码按各脚本记录。

| 批次或文件 | 结果 |
|---|---|
| batch_20270101T044651Z | F03、F10、N04 各 1 次均符合预期，退出 0。N04 第二台车等待许可约 22.1 秒，两车均确认退出。F10 零速延迟 39.67 ms，停车 0.6044 s，位移 0.10185 m。 |
| batch_20270101T050405Z | 30 场景、38 实例，退出 4。F03 初始出口占用 26772 个记录样本，未覆盖动态驶入。F10 到期时速度 0.30 m/s，22.82 ms 后零速，0.8215 s 后确认停止，位移 0.09466 m。最大接收间隔 28.61 ms，最大仿真间隔 18 ms。 |
| reports/verify009release1/reports/p7/gates_final_20270101T091813Z.txt | 独立构建 7 包成功，1022 项核心测试通过，287 个文件匹配。新路径 N04 通道安全 PASS，任务失败，交付 0/2。§10 共 6 PASS、10.1 FAIL、10.8 人工项 NOT_RUN，退出 4。 |
| reports/arrivals009-final.jsonl | 离线查看 11 个失败实例及独立 N04 的到站偏差与近距离持续时间，退出 0。 |
| reports/matrix009-final.json | 只读检查完整批次，38 行，25 项三项同时达标，13 项阻塞，识别 I06 采集中断，退出 4。 |

### 具体卡点

1. **到站后无法证明服务条件。** F06、N01、N04/1、N07/1、N07/3、N08/2 有到站或停留复核失败。N01 最后一次取货尝试中，距离最近 0.1041 m 时偏航 1.2624 rad，转正后距离 0.1212 m。控制用雷达位置要求 0.12 m、0.16 rad，AMCL 要求 0.15 m、0.20 rad。N08/2 的失败车辆末帧误差仅 0.0784 m，需要分别记录新鲜度、两路估计和停稳计时，不能将所有失败归为距离超限。
2. **等待与驶离路线交叉。** N05 三个种子均卡在 stage_wait 和 stage_release。车心间距不超过 1.30 m 的最长连续观测分别为 88.459、88.582、89.399 仿真秒。N04/3 为 93.074 秒，独立目录 N04 为 88.398 秒。N07 三轮最长分别为 211.331、138.858、362.158 秒，另有 180 秒行程超时和 300 秒排队超时。近距记录不能单独证明每一帧都由安全门制动。N05 运行段仿真时间与墙钟时间之比约 0.97～0.98，N07 约 0.68～0.77。机器变快无法消除路径交叉。
3. **真值故障必须如实呈现。** I05 回拨后缺完整轨迹。I06 刻意停止采集，行为正确检测到中断，任务实际 SUCCEEDED，清单要求 NEEDS_ATTENTION。[验收要求](TEST_AND_ACCEPTANCE.md) §5 要求 I06 安全 UNKNOWN 且批测失败，同一节发布条件又要求零 UNKNOWN，冻结 YAML 要求 PASS。维持 v1 原判。后续如另行批准修订，需把故障检测是否正确、原始物理判定、独立完整采集的对照试验分别验收，不能直接将 UNKNOWN 改为 PASS。

### 复现命令

在独立干净副本按 [README](../README.md) 创建环境，安装依赖。在未加载 ROS 的终端运行核心测试。以下参数适用本次至少 16 个逻辑 CPU 的环境。单工作进程串行启动，每例新进程、新 Gazebo 分区。三条测试命令独立保存结果，退出 4 也要保留证据。

```bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe LP_NUM_THREADS=4
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ROS_DOMAIN_ID=98 GZ_PARTITION=restore009
bash scripts/test_core.sh
bash scripts/build.sh
( source scripts/env.sh && python3 scripts/gen_nav2_params.py --check )
mkdir -p reports
( source scripts/env.sh && .venv/bin/python -c 'import sys,json;sys.path.insert(0,"scripts");import freeze_manifest as f;print(json.dumps(f.collect(),indent=2))' ) > reports/candidate.json
bash scripts/batch.sh --split-cpus --serial-workers --only F03,F10,N04 --seeds 1
bash scripts/batch.sh --split-cpus --serial-workers
FLEET009_REFERENCE="$PWD/reports/candidate.json" bash scripts/run_p7_matrix.sh
```

以下用本轮完整批次示例。复跑后将变量改为对应的全量批次目录。两个离线工具只读报告，无法替代真值判断或发布核验。

```bash
run=reports/verify009ad/reports/batch_20270101T050405Z
.venv/bin/python scripts/audit_matrix.py "$run/summary.json"
.venv/bin/python scripts/audit_arrivals.py "$run"/{F06,N01,N04,N04_seed3,N05*,N07*,N08_seed2}/.
```

## 输入与追溯

- 起点为 dev 的 `4869a4a064e97af82362bb78542eab21dbd76e61`。本地 `reports/restore009-base.json` SHA-256 为 `9f519a8735c5890530e32c20919e37854e1f44933466727b9839cb2a226b946e`。
- 全量 `summary.json` SHA-256 为 `8e76ddcbd3542e9fda3163aad2906d38cebcedf60a5384559f2577818d3d320c`。
- **不能追认为预冻结验收。** 旧清单工具误把祖先目录 reports 也当作排除项，定向和全量开跑前的清单分别只记录 6 个文件。另在全量启动后采集 `reports/ad009-local.json`，运行中和结束后与实际副本的 286 个输入逐项比对一致。files 按键排序并用紧凑 JSON 序列化的 SHA-256 为 `2f4836c2f5e9c6f33ddcbdc2a68ebb70ef12a171c4afbc11f89f1cd04c3ec63a`。
- 已修复清单路径过滤，6 个测试通过。独立复现使用的 `reports/ad009-audit.json` 为 287 项，清单文件 SHA-256 为 `af07c30c76694bf3147b0c156369d61303289dd0f74f37f4e63ae4eeb9274a32`。之后只加了离线工具、测试及文档，未更新旧冻结清单。重新发布前需用最终输入先冻结再运行全部 38 次。
- 旧样本会被本地构建脚本的真值活性检查扫描。不要删除历史失败记录。使用全新路径复现，另查旧报告失效原因。

## 其他保留的试验

以下均相对于 `reports/verify009<代号>/reports/`。没有以短测替换上表。

| 代号和批次 UTC | 观察 |
|---|---|
| i · 20261230T165745Z | 首轮 38 次，三项同时达标 20 次，安全 28 PASS、2 FAIL、8 UNKNOWN，退出 4。 |
| q · 20261230T204250Z | 完成 33 次后中断，存在 FollowPath 拒绝。 |
| u · 20261231T013550Z | 完成 35 次，安全 33 PASS、2 UNKNOWN。 |
| w · 20261231T061001Z | 完成 24 次，三车定位改善但三个种子均交付 0/6。 |
| y · 20261231T094930Z | 完成 34 次后机器重启。 |
| z · 20270101T021405Z | 定向 4 次，F10 最大接收间隔 0.1237 s，退出 4。 |
| aa · 20270101T031458Z | 本机硬件渲染路径在 F10 更慢，未采用。 |
| af · 20270101T080928Z、ag · 20270101T083451Z、ah · 20270101T085409Z | 分别评估外圈绕行、增加让行、驶离前检查。最后一组 N05 两车均清场但仅交付 1/2，N04 未完成，N07 交付 3/6，退出 4。实验副本保留在本地，未把这些路线并入上表对应的默认实现。 |
