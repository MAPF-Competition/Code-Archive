# 本地到线上正循环

本仓库不应再把目标设为“本地复刻线上隐藏实例”。隐藏实例的地图、任务流、延迟、密度和线上机器状态都不可完全观测，继续手工制造少量本地实例很容易得到对线上无效的局部优化。

更稳健的目标是建立一个校准系统：

1. 本地实验筛掉明显坏的想法。
2. 本地实验估计候选在哪些 domain 或 case bucket 中可能有效。
3. 线上提交只作为少量校准 probe。
4. 线上和本地的差值写回 pessimistic residual。
5. 后续 gate 使用 residual-adjusted ratio，而不是原始本地 ratio。

## 证据来源

公开信息显示，LoRR 难点主要来自大规模、高密度、有限规划时间、旋转动作模型和 congestion/myopic behavior。历年 Benchmark Archive 会公开 evaluation instances、best-known solutions 和 generator，因此比手写小实例更适合作为 local holdout。

本地 benchmark 应分三层：

- 历史隐藏 holdout：接入 2023/2024 Benchmark Archive 的 Main/Test evaluation instances。
- 官方 generator stratified suite：用 archive generator 系统扫 agent count、density、task distribution、revealNum、errand count、simulationTime、delay、agentCounter。
- 失败回放集：每次线上不如 baseline 后，把对应 bucket 归档，生成一批模仿失败形态的 local cases，长期保留。

## 第一版模型

第一版模型不是学习控制策略，而是一个保守校准模型。输入为：

- 一个或多个本地 paired run 目录，包含 `cases.csv` 和 `metadata.json`。
- `experiments/online_results.csv` 中的线上 per-instance 结果。

模型计算：

```text
local_expected_ratio = matching local case ratio
                    or local domain mean ratio
                    or local overall mean ratio

residual = online_ratio - local_expected_ratio
stored_residual = min(0, aggregate(residual))
```

只保留负 residual。正 residual 不奖励，因为正 residual 容易来自样本偶然性；负 residual 才是防止重复误判的主要信号。

输出写成 gate 可直接消费的格式：

```json
{
  "default_residual": 0.0,
  "buckets": [
    {
      "key": "domain:warehouse",
      "domain": "warehouse",
      "residual": -0.018,
      "notes": "..."
    }
  ]
}
```

现有 gate 会把负 residual 加到本地 ratio 上，再执行 hard/soft thresholds。

## 推荐迭代流程

1. 构建：

```bash
python3 tools/lorrctl.py build
```

2. 跑本地 paired matrix：

```bash
python3 tools/lorrctl.py matrix \
  --config configs/bench/public_full.yaml \
  --candidate-config configs/candidates/scheduler_fast_v1.yaml
```

3. gate 只接受 residual-adjusted 后仍有收益的候选：

```bash
python3 tools/lorrctl.py gate --run-dir <run_dir>
```

4. 线上结果回来后逐实例记录：

```bash
python3 tools/lorrctl.py record-online add \
  --branch <branch> \
  --git-sha <sha> \
  --candidate scheduler_fast_v1 \
  --enabled-modules scheduler_fast_v1 \
  --local-gate PASS_SUBMIT_CANDIDATE \
  --online-score <score-or-N/A> \
  --instance-id <online-instance-id> \
  --online-tasks <candidate-tasks> \
  --baseline-or-prev-tasks <baseline-tasks>
```

5. 用本地 run 和线上日志校准 residual：

```bash
python3 tools/lorrctl.py calibrate-residuals \
  --run-dir <run_dir> \
  --online-log experiments/online_results.csv \
  --output configs/gates/residuals.json
```

6. 下一轮候选必须通过新的 residual-adjusted gate。

## 提交策略

线上提交应是 calibration probe，不是大杂烩实验：

- 一次只开一个 hypothesis。
- 候选只在 guard 覆盖的 domain/agent-count bucket 激活。
- 其他 bucket 返回 baseline。
- 如果线上失败，优先缩小 guard 或回退，而不是继续叠加新技巧。
- 如果线上只有总分而没有实例粒度，candidate 更应保守开启，否则无法知道哪个 bucket 造成损失。

## 当前优先级

优先做：

- congestion-aware guidance / traffic rules。
- runtime-safe time budget 调整。
- domain-guarded scheduler 微改。
- anytime refinement，但必须能随时返回 baseline-quality 初解。
- candidate shadow score + fallback。

谨慎或暂缓：

- 只在自造小图上有效的方法。
- 依赖固定 map 坐标或固定任务分布的方法。
- 平均分提升但 worst bucket 下降的方法。
- 增加 planner/executor latency 的方法。
- 没有 domain guard 的全局替换。

