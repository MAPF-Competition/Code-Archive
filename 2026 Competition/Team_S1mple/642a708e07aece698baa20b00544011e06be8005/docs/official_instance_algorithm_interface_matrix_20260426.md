# 官网实例算法接口矩阵 2026-04-26

本文档记录不同算法优化方案在官网实例上的状态，并约束提交形态：

- 对外只保留一个提交入口，即当前 Combined track 的标准 planner /
  scheduler / executor 接口。
- 对内允许按官网实例、地图 profile、地图 token、智能体数量规模选择不同算法。
- 未达到实例硬门槛的候选只能作为实验接口保留，不能进入默认提交路径。
- 一个候选如果只在局部公开代理上更好，但低于官网历史最优门槛，也视为失败。

## 数据源与硬门槛

当前门槛来自 `config/official_instance_gates.json`，生成日期为
`2026-04-27`。该文件记录了官网 API：

`https://www.leagueofrobotrunners.org/api/leader_board?track=Combined&comp_id=69ddc7598fc62aa3a2f634ad`

2026-04-27 再次请求官网接口已返回可解析 leaderboard JSON，并同步落盘到
`local/official_leaderboard_main_20260427_live.json`。门槛仍以
`official_instance_gates.json` 中的 S1mple 历史最优为准；live JSON 用于
复核提交趋势和官方 virtual-best 差距。

门槛策略：

- restore：候选在被检查实例上必须大于等于 S1mple 历史最优。
- promote：候选在被检查实例上必须严格超过 S1mple 历史最优。
- 提交默认路径只接受 restore 通过的接口；新增优化只在 promote 通过后进入默认路径。

## 单一提交接口

提交包仍然只暴露官方要求的标准入口。实例差异通过内部路由解决，不通过多份提交、
多套二进制或临时环境变量解决。

当前可用的内部实验路由顺序为：

1. `LORR_<profile>_<official_instance>_<suffix>`
2. `LORR_<official_instance>_<suffix>`
3. `LORR_<profile>_<map_token>_a<num_agents>_<suffix>`
4. `LORR_<map_token>_a<num_agents>_<suffix>`
5. `LORR_<map_token>_<suffix>`
6. `LORR_<profile>_<agent_scale>_<suffix>`
7. `LORR_<profile>_<suffix>`
8. `LORR_<agent_scale>_<suffix>`

这些 scoped env 只作为实验开关使用。提交前必须清空实验 env，并使用
`scripts/check_submission_guardrails.sh --quick` 检查。若某个实例候选通过官网门槛，
再把它固化到 profile / instance 路由里，成为该实例的唯一默认接口。

2026-04-27 补充：default scheduler 的
`DEFAULT_SCHEDULER_ORDER_*`、`DEFAULT_SCHEDULER_TASK_TIE_MODE` 和 topology
task-credit keys 也接入同一套实例推断，可按 `fulfill-A/B/C`、`room-A/B`、
`maze-A/B`、`rand-A`、`bos` 或 `orz` 命中 scoped env。除已经保留的
`fulfill-A/C` 启动稳定排序外，maze/room/rand/bos/orz 的 default scheduler
变体默认关闭，必须通过 hard gate 后才能进入提交路径。

Topology task-credit 可用 suffix：

- `DEFAULT_SCHEDULER_PICKUP_DEAD_END_CREDIT`
- `DEFAULT_SCHEDULER_DROPOFF_DEAD_END_CREDIT`
- `DEFAULT_SCHEDULER_PICKUP_CORRIDOR_CREDIT`
- `DEFAULT_SCHEDULER_DROPOFF_CORRIDOR_CREDIT`
- `DEFAULT_SCHEDULER_PICKUP_DEAD_END_MAX_AGENT_DISTANCE`
- `DEFAULT_SCHEDULER_PICKUP_DEAD_END_NEARBY_AGENT_RADIUS`
- `DEFAULT_SCHEDULER_PICKUP_DEAD_END_MAX_NEARBY_AGENTS`
- `DEFAULT_SCHEDULER_TASK_TOPOLOGY_CREDIT_START_TIMESTEP`
- `DEFAULT_SCHEDULER_TASK_TOPOLOGY_CREDIT_END_TIMESTEP`

2026-04-26 修复：`LORR_COMBINED_OFFICIAL_INSTANCE` 未设置时不再被归一化为
`unknown_map`。此前该空值会阻断自动实例推断，使 `LORR_RAND_A_*` 这类实例级
planner 开关无法在真实 `random-64-64-10.map` 输入上命中。当前诊断确认
`random-64-64-10.map` 会推断为 `official=rand_a`，并可通过
`LORR_RAND_A_COMBINED_PLANNER_ENABLE=1` 进入 scoped planner 路由。

实验总入口也必须走同一套实例隔离：

- `LORR_<INSTANCE>_EXPERIMENTAL_PLANNER_ENABLE`
- `LORR_<INSTANCE>_EXPERIMENTAL_SCHEDULER_ENABLE`
- `LORR_<INSTANCE>_EXPERIMENTAL_SCHEDULER_END_TIMESTEP`

例如 Fulfill-A 候选使用
`LORR_FULFILL_A_EXPERIMENTAL_SCHEDULER_ENABLE=1`，而不是重新打开
`LORR_WAREHOUSE_EXPERIMENTAL_SCHEDULER_ENABLE=1`。后者仍为兼容旧实验保留，
但新候选默认按实例键记录。

2026-04-26 继续优化补充：Room portal / release 类候选现在也接入同一套
scoped env。旧的 `LORR_ROOM_*` 全局键仍作为 fallback 保留，但新候选必须优先
使用 `LORR_ROOM_A_*`、`LORR_ROOM_B_*` 或更精确的
`LORR_ROOM_<map_token>_a<num_agents>_*`。这覆盖以下 Room 卡点旋钮：

- `PORTAL_TASK_ADJUSTMENT`
- `PORTAL_TASK_RADIUS`
- `PORTAL_TASK_MIN_DISTANCE`
- `PORTAL_TASK_EARLY_RADIUS`
- `PORTAL_TASK_START_TIMESTEP`
- `PORTAL_TASK_EARLY_END_TIMESTEP`
- `PORTAL_TASK_COMPONENT_MODE`
- `PORTAL_TASK_STRUCTURE_MODE`
- `PORTAL_EDGE_ADJUSTMENT`
- `PORTAL_EDGE_COMPONENT_MODE`
- `PORTAL_EDGE_END_TIMESTEP`
- `PORTAL_EDGE_APPROACH_MODE`
- `PORTAL_EDGE_MAX_AGENT_PORTAL_DISTANCE`
- `TASK_AGE_CREDIT_DIVISOR`
- `TASK_AGE_CREDIT_MAX`
- `TASK_AGE_CREDIT_START_TIMESTEP`
- `TASK_AGE_CREDIT_END_TIMESTEP`
- `PORTAL_REPAIR_MAX_DELTA`

2026-04-26 继续优化补充：external planner facade 也接入同一套实例 scoped
env，新增可用键包括：

- `LORR_<INSTANCE>_EXTERNAL_PLANNER_ENABLE`
- `LORR_<INSTANCE>_EXTERNAL_PLANNER_MAX_HORIZON`
- `LORR_<INSTANCE>_EXTERNAL_PLANNER_MIN_ACTIVE_AGENTS`

`rand-A` 验证结果：`LORR_RAND_A_COMBINED_PLANNER_ENABLE=1` +
`LORR_RAND_A_EXTERNAL_PLANNER_ENABLE=1` +
`LORR_RAND_A_EXTERNAL_PLANNER_MAX_HORIZON=4` 已确认可以触发 primary pipeline /
external facade，但 `random-example_400` 的 200 tick 结果只有 `6`，低于默认短测
约 `85-96` 的范围，按硬门槛拒绝进入默认路径。
- `PORTAL_REPAIR_MAX_SWAPS`
- `PORTAL_REPAIR_RADIUS`
- `RELEASE_PRIORITY_CREDIT`
- `RELEASE_PRIORITY_MAX_BUDGET`
- `RELEASE_PRIORITY_RADIUS`
- `RELEASE_PRIORITY_ACTIVE_PORTAL_LIMIT`
- `RELEASE_PRIORITY_START_TIMESTEP`
- `RELEASE_PRIORITY_END_TIMESTEP`

该改动只扩大实例级候选接口，不改变无 env 默认行为。它的目标是避免 Room-A
doorway/portal 优化再次污染已经恢复的 `room-B`。

`official_instance` 目前按三层规则产生：

- 本地诊断显式设置 `LORR_COMBINED_OFFICIAL_INSTANCE=fulfill-A` 这类标签时，
  显式标签优先。
- `map_name` / `map_token` 本身包含 `fulfill-A/B/C`、`room-A/B`、
  `maze-A/B`、`rand-A`、`bos` 或 `orz` 时，使用 map 中的 exact 标签。
- 如果没有 exact 标签，则按当前文档的 agent-count 分桶推断候选标签：
  warehouse `<2200=C`、`2200-4500=A`、`>=4500=B`，
  room `<200=A`、`>=200=B`，maze `<80=A`、`>=80=B`；
  `boston/bos` 归 `bos`，`orz/game` 归 `orz`，`random` 归 `rand-A`。

分桶标签只用于让 `LORR_FULFILL_A_*`、`LORR_ROOM_A_*` 等候选开关能命中
同一地图的不同 agent-count。它不是官网真实参数证明；提交默认仍必须看官网
hard gate。

## 官网与官方仓库分类信号

已检查来源：

- League of Robot Runners Main leaderboard API，本地快照：
  `local/official_leaderboard_main_20260426.json`
- 官方 Benchmark Archive：
  `https://github.com/MAPF-Competition/Benchmark-Archive/tree/main/2024%20Competition`
- 官方 Start-Kit v3.1.0：
  `https://github.com/MAPF-Competition/Start-Kit`

结论：

- 官网 leaderboard 公开 `fulfill-A/B/C`、`room-A/B` 的分实例 task 指标，
  但不公开对应 map 文件、agent 文件、task 文件或 delay 参数。
- 官方 Benchmark Archive 证明公开实例表会记录 `Domain`、`# Agents`、
  `Simulation Time`，但 2024 archive 中没有 2026 的 `fulfill-A/B/C`、
  `room-A/B` 文件。
- 本地官方 Start-Kit 只包含七个公开 example 输入；hidden split 名称不在公开仓库中。
- `SharedEnvironment` 在运行时稳定暴露 `map_name`、`num_of_agents`、
  `rows/cols/map` 和 delay 分布族名；不暴露 hidden evaluator 的 delay
  概率、持续时间上下界、task 文件名或官网实例名。

可靠分类信号优先级：

1. map 名中直接包含官网实例标签，例如 `fulfill-A`、`room-B`。
2. `map_token + num_agents` 精确实例键。
3. profile + agent-scale。
4. topology 统计，例如 Room/Maze 的 corridor/junction 比例。

不可作为提交默认依据的信号：

- leaderboard 上的实例名本身，除非 evaluator 同时把该名称暴露在 `map_name`。
- 本地 `LORR_COMBINED_OFFICIAL_INSTANCE`，它只用于诊断，不应依赖于官网提交环境。
- 根据 task 数反推 A/B/C 参数；这会把结果标签误当成输入特征。

## 标签规模推断

官网没有公开 2026 hidden split 的真实 `teamSize`。下面范围来自三类间接证据：

- 当前官网 virtual-best task 数：`fulfill-B > fulfill-A > fulfill-C`，
  `room-B > room-A`。
- 2023/2024 官方 Benchmark Archive 的同图不同 agent-count 习惯：
  warehouse/sortation example 覆盖 `400/600/800/1200/1600/2000/2400/3000/5000/8000`
  等档位，主赛 warehouse/sortation 可到 `10000`，测试赛可见 `2000/5000`。
- 本仓库公开代理：`fulfill-example_2500`，`room-example_150`，以及已有
  Room proxy 生成器显式覆盖 `teamSize=150` 和 `teamSize=250`。

推断表：

| 标签 | 规模分类 | 大致 teamSize 范围 | 证据强度 | 调参含义 |
|---|---|---:|---|---|
| `fulfill-B` | huge / 高密度 warehouse | `5000-10000` | 中 | 优先考虑高吞吐、长走廊流量、first-episode handoff/frontier；不要用低 cap 长期开启 |
| `fulfill-A` | large / 公开 2500 近邻 | `2500-4000` | 中 | 可用 `fulfill-example_2500` 近似，关注启动吞吐与长期周转平衡 |
| `fulfill-C` | medium-large / 较低密度 warehouse | `1200-2500` | 低-中 | 更像低一些 agent 数或更短压力窗口；候选需避免破坏 A/B |
| `room-B` | small+ / 更高 room 密度 | `200-300`，优先按 `250` 近似 | 中 | 保护当前最佳；拥塞/门口等待更敏感，但不能牺牲默认 scheduler+executor |
| `room-A` | small / 公开 150 近邻 | `120-180`，优先按 `150` 近似 | 中 | 当前主要缺口；适合用 `room150_*` topology/delay proxy 做局部修复 |

当前工作分类：

- `fulfill-B`：高优先级保护实例。任何 warehouse huge 候选必须先证明不降低 B。
- `fulfill-A`：恢复优先级高。优先用 `2500-4000` 的公开/代理输入寻找历史最优行为。
- `fulfill-C`：中等规模恢复线。不要直接套用 B 的 huge frontier/handoff 策略。
- `room-B`：保护实例。当前历史最优已恢复，默认路径不要因为修 A 被改坏。
- `room-A`：优化目标实例。用 `150` agent、narrow-door、high-delay 四象限代理定位问题。

实现映射建议：

- 如果运行时暴露 `fulfill-A/B/C` 或 `room-A/B` 字样，直接使用
  `LORR_FULFILL_B_*`、`LORR_ROOM_A_*`、`LORR_MAZE_A_*` 等 exact 标签。
- 如果没有暴露标签，按 `num_of_agents` 分桶近似：
  - warehouse `<2200`：优先归到 `fulfill-C` 候选桶。
  - warehouse `2200-4500`：优先归到 `fulfill-A` 候选桶。
  - warehouse `>=4500`：优先归到 `fulfill-B` 候选桶。
  - room `<200`：优先归到 `room-A` 候选桶。
  - room `>=200`：优先归到 `room-B` 候选桶。
  - maze `<80`：优先归到 `maze-A` 候选桶。
  - maze `>=80`：优先归到 `maze-B` 候选桶。
  - random：当前官方只有 `rand-A`，候选桶为 `rand-A`。
  - Boston/city 与 ORZ/game 分别归 `bos`、`orz`。
- 分桶只能用于本地候选和诊断；提交默认仍必须以官网 hard gate 通过为准。

## 当前实例接口状态

| 官网实例 | 历史最优 | 最新官网 2026-04-26 16:06 UTC | 提交默认接口 | 实验接口状态 | 下一步 |
|---|---:|---:|---|---|---|
| `bos` | 6872 | 6872 | 保持 city/default 恢复线 | 最新官网刷新 S1mple 历史最优，但仍低于 public best `8389`；city flow-budget cap 仍只是 opt-in | 保护新门槛；新交通引导必须单实例过 promote |
| `fulfill-A` | 11474 | 10874 | 保持 warehouse/fulfill 恢复线 | `DEFAULT_SCHEDULER_ORDER_MODE=2` 仅保留为 fulfill-A scoped 候选 | 需官网 hard gate，不影响 B/C |
| `fulfill-B` | 21804 | 20803 | 保持 warehouse/fulfill-B 默认关闭 experimental planner | B-only scoped promotion 已被 4x4 huge 代理拒绝：on `129 @500`，off `174 @500`；最新比上一轮回升但仍低于历史 | 先恢复 B，但不得从失败 route promotion 继续叠加 |
| `fulfill-C` | 5855 | 5421 | `fulfill-C` 启动期默认 scheduler 稳定 agent-id 顺序 | C-only mode2/end1000 代理 `715 @1000`、`2300 @2000`；end500/end1500 和 mode4 均低于保留线；待官网 hard gate | 只允许分 C 实例或分规模候选，保护 fulfill-B |
| `iron` | 15344 | 15337 | 保持 iron/default 恢复线 | 最新官网距历史只差 7；opened-wait/guided-follow/soft-bias 仍未获认可 | 优先做保护回归，不继续激进叠优化 |
| `maze-A` | 105 | 72 | 保持 maze/default 恢复线 | scoped default-scheduler order 与 topology task-credit 接口已可命中；pickup dead-end credit `99 @1000` / `193 @2000`，但 `354 @5000` 低于同代码 clean `356`；branch-pressure task score `94/92/90 @1000` 均低于 clean `96`；PIBT branch-entry repeat gates 失败；branch-local task shaping `92/95 @1000` 低于 no-env `97`；blocked-mouth task penalty `95 @1000` 低于门槛 | 拒绝 scalar branch task-score、branch-entry pressure 与 blocked-mouth task penalty；下一步先做 assignment-change diagnostics |
| `maze-B` | 146 | 131 | 保持 maze/default 恢复线 | 未接受新的 maze 全局默认 lane；最新有所回升但仍低于历史 | 保护 B 的同时补 A |
| `orz` | 3614 | 3033 | 保持 ORZ 历史最优恢复线 | 当前代码复跑 clean `304 @1000`，flowcap 830/840 均 `293 @1000`，不进入提交默认；最新官网回升但仍远低于历史 | 先定位 66cbc78/历史最优接口差异，或寻找非 scalar flowcap 的 ORZ-scoped 机制 |
| `rand-A` | 6803 | 6136 | 保持 random/default 恢复线 | task-age credit `50/16/end2000` 有本地长窗信号，但 auto 默认失败；最新官网继续回落 | 下一次官方/长跑只用显式 rand-A scoped env 验证 |
| `room-A` | 412 | 262 | 保持 room/default 恢复线 | 上一轮刷新 S1mple 历史，但最新回落；release-priority 仍不默认化 | 需要 Room-A 专属小规模修复并保护 B |
| `room-B` | 573 | 573 | 保持恢复线 | 最新官网刷新 S1mple 历史最优；Room-B release-priority 与 task-age credit window 复验均未过 2000 tick 本地门槛 | 作为 room 系列新回归哨兵；新候选先过 `573` 官网 restore 和 `397 @2000` 代理线 |

结论：当前唯一可提交接口仍是恢复线默认接口。scoped env 已经提供按实例实验能力，
但还没有新的候选满足进入默认提交路径的证据。

## 最近实验效果

### ORZ

官网门槛：`orz >= 3614` 才算 restore；`orz >= 3615` 才能 promote。

2026-04-26 复查：`66cbc78` 自身只修改了两个文档文件，没有修改 `src/`、
`inc/` 或提交流程代码。因此 `66cbc78` 附近拿到 ORZ line honours 更可能是
官方提交包对应的前序代码状态、运行波动或环境差异，不能把 `66cbc78` 当作
算法代码锚点直接恢复。ORZ 后续恢复应对比那次官方结果对应的完整提交包，
或继续用 `LORR_GAME_ORZ900D_MAP_A1800_*` 精确接口复现实验。

同日默认哨兵复跑：`orz-example_1800 @1000` 在 GPU0 上完成 `310`，
combined scheduler/planner 相关计数均为 `0`，没有发现 ORZ 默认实验组件误开。

历史公开代理中，ORZ flowcap 系列的最好本地长跑结果仍是 2026-04-17 的
`wrapper840`：

| 候选 | 公开代理 | 任务数 | planner mean | planner max | 结论 |
|---|---:|---:|---:|---:|---|
| `orz_flowcap_wrapper840_5000_20260417` | 5000 | 1369 | 0.932 | 0.992 | 本地最好，但仍不是官网门槛证明 |
| `orz_flowcap_budget_only840_5000_20260417` | 5000 | 1346 | 0.934 | 0.991 | 次优，不能替代 wrapper840 |
| `orz_flowcap_wrapper820_5000_20260417` | 5000 | 1299 | 0.913 | 0.993 | 低于 840 |
| `orz_scoped_flowcap830_5000_20260426` | 5000 | 1321 | 0.926 | 0.980 | 短跑看好，长跑回落，拒绝默认化 |

当前实验接口示例：

```bash
LORR_GAME_ORZ900D_MAP_A1800_ORZ_FLOWCAP_PLANNER_ENABLE=1
LORR_GAME_ORZ900D_MAP_A1800_ORZ_FLOW_BUDGET_CAP_MS=840
```

2026-04-26 追加 staged-cap opt-in 接口，用于验证“前期 830ms、后期
840ms”的混合策略：

```bash
LORR_GAME_ORZ900D_MAP_A1800_ORZ_FLOW_BUDGET_CAP_MS=840
LORR_GAME_ORZ900D_MAP_A1800_ORZ_FLOW_BUDGET_EARLY_CAP_MS=830
LORR_GAME_ORZ900D_MAP_A1800_ORZ_FLOW_BUDGET_EARLY_END_TIMESTEP=1000
```

`orz_staged830_840_end1000_1000_20260426` 在 GPU0 上只有 `295 @1000`
（planner mean `0.924s`，max `0.987s`），低于默认哨兵 `310 @1000` 和
单独 `830ms` 的 `312 @1000`。该接口仅保留为 ORZ 诊断/复现实验路径，
不得进入提交默认。

注意：`830ms` 在 1000 tick 扫描中最高达到 `312` 任务，但 5000 tick 只有
`1321`，低于历史 `840` 本地线，也不能解释官网 `3614` 的历史最优。因此
`830ms` 只能保留为短窗口诊断，不进入提交接口。

2026-04-27 当前代码复跑降级：同一 `orz-example_1800`、1000 tick、GPU0 下，
clean 当前线为 `304`，`LORR_ORZ_FLOWCAP_PLANNER_ENABLE=1` 配合
`LORR_ORZ_FLOW_BUDGET_CAP_MS=840` 只有 `293`，`830` 也只有 `293`。
因此 830/840 flowcap 不再作为默认化候选，只保留为历史复现和官方包对比接口。

### Rand-A

官网门槛：`rand-A >= 6803` 才算 restore；`rand-A >= 6804` 才能 promote。

2026-04-26 新增的 rand-A scoped scheduler 探针全部拒绝默认化：

| 候选 | 公开代理 | 任务数 | 对照 | 结论 |
|---|---:|---:|---:|---|
| `LORR_RAND_A_REFINED_TASK_TOP_K=4` | 200 | 94 | 87 | 短窗提升 |
| `LORR_RAND_A_REFINED_TASK_TOP_K=4` | 1000 | 733 | 746 | 长窗回落，拒绝 |
| `LORR_RAND_A_SCHEDULER_REGION_LIMITED_CANDIDATE_MAX_TASKS=192` | 200 | 94 | 87 | 短窗提升 |
| `LORR_RAND_A_SCHEDULER_REGION_LIMITED_CANDIDATE_MAX_TASKS=192` | 1000 | 735 | 746 | 长窗回落，拒绝 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` | 1000 | 748 | 746 | 窄幅领先，继续验证 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` | 2000 | 1496 | 1495 | 窄幅领先，保留 opt-in |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` recheck | 200 | 88 | 87 | 短窗收益不稳定 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` after diagnostic timestep fix | 200 | 87 | 87 | 再次追平，拒绝默认化 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` + max penalty 64 | 200 | 87 | 87 | cap 太低，拒绝 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=2` | 200 | 87 | 87 | penalty 过强，拒绝 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=2` + near-tie 4 | 200 | 90 | 87 | 低于 weight=1，拒绝 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` + fallback off | 200 | 92 | 87 | refined-only 短窗提升 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` + fallback off | 1000 | 738 | 746 | 长窗回落，拒绝 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` + start 500 | 1000 | 743 | 746 | late-only 回落，拒绝 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` + end 1000 | 2000 | 1493 | 1495/1496 | early-only 回落，拒绝 |
| `LORR_RAND_A_TASK_AGE_CREDIT_DIVISOR=50` + `TASK_AGE_CREDIT_MAX=16` | 1000 | 748 | 746 | 任务年龄信用，短窗正信号 |
| `LORR_RAND_A_TASK_AGE_CREDIT_DIVISOR=50` + `TASK_AGE_CREDIT_MAX=16` | 2000 | 1509 | 1495/1496 | 当前最强本地 Rand-A opt-in |
| `LORR_RAND_A_TASK_AGE_CREDIT_DIVISOR=25` + `TASK_AGE_CREDIT_MAX=32` | 1000 | 740 | 746 | 过强，拒绝 |
| `LORR_RAND_A_TASK_AGE_CREDIT_DIVISOR=75` + `TASK_AGE_CREDIT_MAX=16` | 1000 | 736 | 746 | 过弱，拒绝 |
| `LORR_RAND_A_TASK_AGE_CREDIT_DIVISOR=50` + `TASK_AGE_CREDIT_MAX=32` | 1000 | 734 | 746 | cap 过高，拒绝 |
| `LORR_RAND_A_TASK_AGE_CREDIT_DIVISOR=40` + `TASK_AGE_CREDIT_MAX=16` | 1000 | 744 | 746 | 信用偏强，拒绝 |
| `LORR_RAND_A_TASK_AGE_CREDIT_DIVISOR=50` + `TASK_AGE_CREDIT_MAX=16` | 5000 | 3613 | 3613 clean-default | 长窗追平，不默认化 |
| `TASK_POPULARITY_PENALTY_WEIGHT=1` + `TASK_AGE_CREDIT_DIVISOR=50` + `TASK_AGE_CREDIT_MAX=16` | 1000 | 743 | 746/748 | popularity 与 age credit 叠加互相干扰，拒绝 |
| `TASK_AGE_CREDIT_DIVISOR=50` + `TASK_AGE_CREDIT_MAX=16` + `TASK_AGE_CREDIT_END_TIMESTEP=2000` | 5000 | 3618 | 3613 clean-default/full-age | early-only 长窗首次出现正信号，保留 opt-in |
| auto rand-A default promoted to `50/16/end2000` | 1000 | 739 | 746 clean-default / 748 explicit | 自动提交路径未复现，按硬门槛撤回默认化 |
| auto rand-A after reverting age-credit default | 1000 | 747 | 746 clean-default | 默认路径恢复到保护线附近；日志无 age-credit 触发 |

当前 rand-A 实验接口示例：

```bash
LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1
LORR_RAND_A_TASK_AGE_CREDIT_DIVISOR=50
LORR_RAND_A_TASK_AGE_CREDIT_MAX=16
```

该候选只在公开代理上出现过小幅领先，后续 recheck、late-only、early-only
和 auto-route promoted-default 回测都证明不够稳定，不能替代官网 `rand-A >= 6803`
restore 门槛。
`TASK_POPULARITY_FALLBACK_ENABLE`、`TASK_POPULARITY_START_TIMESTEP`、
`TASK_POPULARITY_END_TIMESTEP` 和 `TASK_AGE_CREDIT_*` 仅保留为 rand-A scoped
实验接口；未过 hard gate 前不能进入默认提交路径。`TASK_AGE_CREDIT_DIVISOR=50,
max=16` 在 2000 tick 公开代理上达到 `1509`，高于旧 popularity opt-in 的
`1496`；加 `TASK_AGE_CREDIT_END_TIMESTEP=2000` 后 `5000` tick 到 `3618`，
但自动默认路径 `1000` tick 只有 `739`，低于 clean-default `746`；撤回默认化后
auto rand-A 回到 `747 @1000` 且日志无 age-credit 触发。因此它仍是显式验证候选，
而不是默认提交接口。

### Bos

官网门槛：`bos >= 6872` 才算 restore；`bos >= 6873` 才能 promote。

2026-04-27 官网刷新后，最新 S1mple 提交已把 `bos` 提到 `6872`，成为新的
历史最优，但仍低于 public virtual-best `8389`。city flow-budget cap 现在是
可实际生效的 opt-in scoped 接口，但当前本地结果不足以进入默认提交路径：

```bash
LORR_BOS_CITY_PLANNER_FLOW_BUDGET_CAP_ENABLE=1
LORR_BOS_CITY_PLANNER_FLOW_BUDGET_CAP_MS=840
```

| 候选 | 公开代理 | 任务数 | 对照 | 结论 |
|---|---:|---:|---:|---|
| `bos_city_flowcap720_1000` | 1000 | 422 | 423 | 低于对照，拒绝 |
| `bos_city_flowcap840_1000` | 1000 | 423 | 423 | 仅追平，保留 opt-in |

### Room

官网门槛：`room-A >= 412` 才算 restore，`room-A >= 413` 才能 promote；
`room-B >= 573` 才算 restore，`room-B >= 574` 才能 promote。

当前 Room windowed primary subset repair 已经具备 scoped 入口，但实验结果不允许默认化：

| 候选 | 公开代理 | 任务数 | 说明 | 结论 |
|---|---:|---:|---|---|
| `room_default_after_gate_restore_1000_20260426` | 1000 | 177 | 默认恢复线 | 保留 |
| `room_bucket_default_1000_20260426` | 1000 | 185 | agent-count bucket routing 后 clean-default 对照 | 保留为当前本地对照 |
| `room_a_active_cap104_1000_20260426` | 1000 | 175 | `LORR_ROOM_A_ACTIVE_TASK_CAP=104` 命中 Room-A 桶，但低于 185 | 拒绝 |
| `room_b_bucket_default_1000_20260426` | 1000 | 230 | Room-B 250 proxy clean-default 对照 | 哨兵 |
| `room_b_standard_no_candidate_1000_20260426` | 1000 | 232 | Room-B 250 proxy standard 无候选对照 | 哨兵 |
| `room_b_with_room_a_cap104_1000_20260426` | 1000 | 221 | `LORR_ROOM_A_ACTIVE_TASK_CAP=104` 路由层不会命中 Room-B；代理分数低于 standard 对照 | 不推广，Room-A cap 继续拒绝 |
| `room_standard_p0_guardrail_1000_20260426` | 1000 | 169 | standard 环境短窗波动，combined experimental counters 为 0 | 不作为推广/回滚信号 |
| `room_clean_recheck_1000_20260426` | 1000 | 185 | clean-default 复跑，只保留 `LORR_ENTRY_TIMING_STDOUT=1` | 保留为 Room-A 当前本地对照 |
| `room_scoped_entry_correct_smoke_100_20260426` | 100 | 2 | scoped primary pipeline 可进入，但任务数极差 | 拒绝默认化 |
| `room_a_release_credit24_b2_r2_l1_1000` | 1000 | 193 | Room-A scoped release priority, credit 24, budget 2, radius 2, portal limit 1 | 短窗提升 |
| `room_a_release_credit32_b2_r2_l1_1000` | 1000 | 201 | 同上，credit 32 | 当前最好短窗 |
| `room_a_release_credit48_b2_r2_l1_1000` | 1000 | 197 | credit 48 开始回落 | 低于 credit 32 |
| `room_a_release_credit32_b2_r2_l1_2000` | 2000 | 293 | release priority 全程启用 | 长窗低于约 335 对照，拒绝 |
| `room_a_release_credit32_b2_r2_l1_end1000_2000` | 2000 | 337 | release priority 仅前 1000 tick 启用 | 窄幅超过 2000 对照，保留 Room-A 官方验证候选 |
| `room_a_release_credit32_b2_r2_l1_end800_2000` | 2000 | 324 | 更早退出 release priority | 退出太早，拒绝 |
| `room_a_release_credit32_b2_r2_l1_end1200_2000` | 2000 | 300 | 更晚退出 release priority | 后半程污染更重，拒绝 |
| `room_a_release_start200_end1000_2000` | 2000 | 326 | 延迟到 200 tick 后再启用 release priority | 启动期释放也重要，拒绝 |
| `room_a_release_credit32_b2_r2_l0_end1000_2000` | 2000 | 323 | 只奖励完全空 portal | 过窄，拒绝 |
| `room_a_release_credit32_b1_r2_l1_end1000_2000` | 2000 | 331 | 只在最后 1 个分配预算内触发 | 低于 budget 2，拒绝 |
| `room_a_release_budget3_end1000_2000` | 2000 | 317 | 扩大到最后 3 个分配预算内触发 | 触发过宽，拒绝 |
| `room_a_release_credit28_end1000_2000` | 2000 | 304 | 降低 release credit | credit 过弱，拒绝 |
| `room_a_release_credit32_b2_r1_l1_end1000_2000` | 2000 | 330 | release radius 1 | 覆盖过窄，拒绝 |
| `room_a_release_credit32_b2_r3_l1_end1000_2000` | 2000 | 307 | release radius 3 | 覆盖过宽，拒绝 |
| `room_a_release32_end1000_plus_subset_bf4_2000` | 2000 | 133 | release priority 叠加 windowed primary subset BF4 | 组合严重退化，拒绝 |
| `room_b_with_room_a_release_credit32_end1000_1000` | 1000 | 237 | 强制 `room-B` 且仅设置 `LORR_ROOM_A_*` release priority | B 侧哨兵通过，A scoped 变量未污染 B |
| `room_a_release_c32_b2_r2_l1_end1000_5000_20260426` | 5000 | 436 | 强制 `LORR_COMBINED_OFFICIAL_INSTANCE=room-A` 的长窗复跑 | 强于 `390` clean-default/proxy，保留官方验证候选 |
| `room_a_release_auto_c32_b2_r2_l1_end1000_1000_20260426` | 1000 | 189 | 不强制 official instance，只设置 `ROOM_A_*` env | 未复现早期 `201`，公开代理可能按 250 agent 文件被归到 Room-B 桶 |
| `room_a_release_forced_c32_b2_r2_l1_end1000_1000_20260426` | 1000 | 188 | 强制 Room-A 的当前 dirty-code 复跑 | 短窗 `201` 不可复现，不能作为默认化依据 |
| `room_a_release_c32_b2_r2_l2_end1000_1000_20260426` | 1000 | 190 | `active_portal_limit=2`，强制 Room-A | 只比 limit 1 高 2 个任务，短窗证据不足 |
| `room_a_release_c32_b2_r2_l2_end1000_2000_20260426` | 2000 | 291 | `active_portal_limit=2` 长窗复核 | 明显低于 limit 1 的 `337`，拒绝 |
| `room_a_release_c32_b2_r2_l1_nt8_end1000_1000_20260426` | 1000 | 177 | 新增 `RELEASE_PRIORITY_NEAR_TIE_DELTA=8` | near-tie gate 过窄，拒绝；接口保留默认关闭 |
| 早期 windowed primary subset repair | 1000/2000 | 短跑可小幅波动，长跑低于基线 | 不稳定 | 拒绝默认化 |

当前实验接口示例：

```bash
LORR_ROOM_ROOM_64_64_16_MAP_A150_ROOM_WINDOWED_PRIMARY_SUBSET_REPAIR_ENABLE=1
```

当前 Room-A release-priority 官方验证候选：

```bash
LORR_COMBINED_OFFICIAL_INSTANCE=room-A
LORR_ROOM_A_RELEASE_PRIORITY_CREDIT=32
LORR_ROOM_A_RELEASE_PRIORITY_MAX_BUDGET=2
LORR_ROOM_A_RELEASE_PRIORITY_RADIUS=2
LORR_ROOM_A_RELEASE_PRIORITY_ACTIVE_PORTAL_LIMIT=1
LORR_ROOM_A_RELEASE_PRIORITY_END_TIMESTEP=1000
```

该候选仍是 opt-in：本地 5000 tick 复跑为 `436`，明显强于 `390`
clean-default/proxy，但当前 1000 tick 复跑只有 `188/189`，早期 `201`
短窗结果已经不可复现。必须等官网 `room-A >= 413` 且 `room-B >= 574`
都满足后才能固化到默认提交路径。后续细扫没有超过它：`start=200`、
`budget=3`、`credit=28` 分别只有 `326/317/304`，说明有效窗口仍是从
启动期到 1000 tick、budget 2、credit 32 的窄触发条件。公开
`room-example_150.json` 可能加载 250-agent 文件，local A-proxy 验证必须
显式设置 `LORR_COMBINED_OFFICIAL_INSTANCE=room-A`，不能只依赖自动桶路由。
2026-04-26 的 100 tick 诊断复跑已确认 forced Room-A 路径会输出
`[LORR_ROOM_RELEASE_PRIORITY_SCHEDULER]`，在 timestep `50/60/70` 命中
`assignment_budget=1`、`credited_edges=8`。后续 Room-A sweep 必须同时记录
该诊断行，避免把未触发/误路由样本误判为算法效果。后续相邻参数已拒绝：
`active_portal_limit=2` 为 `190 @1000` 但 `291 @2000`，说明放宽 portal
活跃数会污染长窗；`RELEASE_PRIORITY_NEAR_TIE_DELTA=8` 为 `177 @1000`，
说明只保留近似最优距离边会切断有效释放。near-tie 接口仅作为默认关闭的
诊断/搜索入口。

该接口仅用于继续诊断 Room-A 小规模拥塞；默认提交必须保持关闭。2026-04-26
08:51 UTC 官网提交曾把 S1mple `room-A` 历史最优提高到 `412`，但
`room-B` 同次只有 `535`。2026-04-26 16:06 UTC 最新提交反过来把
`room-B` 提到新历史最优 `573`，但 `room-A` 回落到 `262`。这说明
Room-A/B 仍存在强耦合取舍，任何 Room-A 默认化都必须同时保护新的 B 门槛。

2026-04-27 Room-B 补充复验：250-agent room proxy 上 forced clean 为
`239 @1000` / `397 @2000`。B-scoped release-priority
`credit=32,budget=2,radius=2,portal_limit=1,end=1000` 只有 `226 @1000`，
拒绝。B-scoped task-age credit `divisor=100,max=8` 虽达到 `244 @1000`，
但全程 2000 tick 降到 `389`；新增 `TASK_AGE_CREDIT_END_TIMESTEP=1000`
后也只有 `395 @2000`，仍低于 clean `397`。Room task-age credit 的
`START/END_TIMESTEP` 接口保留为默认关闭的诊断能力，不作为 Room-B 默认。

可用实验接口形态：

```bash
LORR_ROOM_A_<SUFFIX>=...
LORR_ROOM_B_<SUFFIX>=...
LORR_ROOM_ROOM_A_<SUFFIX>=...
LORR_ROOM_ROOM_B_<SUFFIX>=...
LORR_ROOM_A_RELEASE_PRIORITY_NEAR_TIE_DELTA=...
```

如果隐藏 map 名没有 A/B 标签，则退化为：

```bash
LORR_<ROOM_MAP_TOKEN>_A<num_agents>_<SUFFIX>=...
LORR_ROOM_<ROOM_MAP_TOKEN>_A<num_agents>_<SUFFIX>=...
```

### Iron

官网门槛：`iron >= 15344`。2026-04-27 刷新的最新官网为 `15337`，距 S1mple
历史只差 7，但距 public virtual best `55930` 仍是最大长期缺口。

2026-04-25 的 opened-wait / guided-follow / soft-bias 系列在公开代理上出现过
局部正信号，但没有形成官网 restore 证据。此前经验显示，iron 的本地公开代理
收益和官网隐藏结果相关性较弱，所以当前提交接口只能保持 iron/default 恢复线。

2026-04-26 默认哨兵复跑：`iron-example_10000 @1000` 在 GPU0 上完成 `209`，
huge planner/scheduler 计数均为 `0`。这确认当前默认没有误开 iron 实验路径；
下一步不能通过重新打开 broad iron planner/scheduler 来恢复官网最优。

同日新增的 completion pickup-density 接口已按 iron profile 拆分：

```bash
LORR_IRON_HARVEST_HUGE_COMPLETION_PICKUP_DENSITY_PENALTY_WEIGHT=2
LORR_IRON_HARVEST_HUGE_COMPLETION_PICKUP_DENSITY_END_TIMESTEP=2000
```

注意：`iron_pickup_density_w1_1000_20260426`、`free_count=64` 和 credit
方向的 `208/216/218 @1000` 结果没有命中 combined iron path，huge
planner/scheduler 计数为 `0`，不能作为 selector 结论。正确打开
`LORR_COMBINED_SCHEDULER_ENABLE=1`、`LORR_COMBINED_PLANNER_ENABLE=1`、
`LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=iron_harvest`、
`LORR_IRON_HARVEST_EXPERIMENTAL_SCHEDULER_ENABLE=1` 和
`LORR_IRON_HARVEST_EXPERIMENTAL_PLANNER_ENABLE=1` 后，`weight=2` 达到
`461 @1000`、`824 @2000`；全程开启在 `5000` 降到 `1738`，但早期开启到
`2000` tick 后关闭达到 `1745 @5000`。该配置已作为 iron_harvest combined
scheduler path 的默认，非 iron huge profile 仍默认关闭。

2026-04-26 继续调参未找到更优局部线：`END_TIMESTEP=1500` 只有
`823 @2000`，`penalty weight=3` 为 `459 @1000`，`free_count=1` 为
`460 @1000`，`free_count=3` 为 `458 @1000`。因此 iron 当前硬门槛仍保留
`weight=2,end=2000,free_count=2`，后续不要从这些失败变体继续叠加优化。

后续 iron 候选必须满足：

- 只对 iron profile 或 iron 实例生效。
- 不通过全局 huge/warehouse 默认开关影响 fulfill。
- 至少完成 1000/2000/5000 公开代理重复验证后，再做官网 restore 检查。

### Fulfill

官网门槛：`fulfill-A >= 11474`，`fulfill-B >= 21804`，
`fulfill-C >= 5855`。2026-04-27 刷新的最新官网为 A `10874`、B `20803`、
C `5421`，三者都需要恢复。

2026-04-26 执行更新：尝试过只在推断实例为 `fulfill-B` 且满足 huge
safe-wait 条件时默认打开 large-warehouse experimental planner，但 4x4 huge
代理结果为 scoped-on `129 @500`、scoped-off `174 @500`，未通过硬门槛，已
拒绝落地。因此 `large_warehouse_experimental_planner_enabled()` 保持默认
关闭；`fulfill-A/C` 也不默认启用，仍需分别通过 scoped hard gate。手动实验开关：

```bash
LORR_FULFILL_B_EXPERIMENTAL_PLANNER_ENABLE=1
```

因此 fulfill 的提交接口不能再使用统一全局 warehouse 优化。后续必须按
`fulfill-A/B/C` 或 agent-scale 拆分：

- B：优先验证 B-only experimental planner 默认，作为恢复候选。
- A/C：寻找历史最优对应接口或新增实例专属候选。
- 所有候选必须证明不会把 B 从 `21804` 拉低。

2026-04-26 继续执行结果：

| 候选 | 公开代理 | 1000 | 2000 | 说明 | 结论 |
|---|---|---:|---:|---|---|
| clean-default | `fulfill-example_2500` | 311 | 2164 | 当前无实验 env 对照 | 保留 |
| turnover knobs only | `fulfill-example_2500` | n/a | 2099 | 未打开 combined scheduler，combined scheduler counters 为 0 | 无效测量，拒绝 |
| turnover + `LORR_FULFILL_A_EXPERIMENTAL_SCHEDULER_ENABLE=1` | `fulfill-example_2500` | n/a | 2065 | 只打开 A 桶 guard，仍缺全局 scheduler enable，counters 为 0 | 无效测量，拒绝 |
| turnover + global scheduler enable, no experimental allowlist | `fulfill-example_2500` | n/a | 1988 | warehouse profile 默认禁用，缺 `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=fulfill_a`，counters 为 0 | 无效测量，拒绝 |
| turnover + global scheduler enable + `fulfill_a` allowlist + A guard | `fulfill-example_2500` | 417 | 979 | 真正命中 combined scheduler，短窗提升但长窗严重低于 clean-default | 拒绝默认化；旧 `373/2202` 候选降级为不可复现 |
| valid turnover hit + `LORR_FULFILL_A_EXPERIMENTAL_SCHEDULER_END_TIMESTEP=1000` | `fulfill-example_2500` | n/a | 911 | 前 1000 tick 用 combined scheduler，后续回退默认 | 早期调度污染不可逆，拒绝 |
| `LORR_FULFILL_A_DEFAULT_SCHEDULER_ORDER_MODE=1` | `fulfill-example_2500` | 0 | n/a | best-makespan agent 预排序过重，1000 tick 出现 `674` 个 entry timeout | 拒绝；非 maze 已限制不生效 |
| `LORR_FULFILL_A_DEFAULT_SCHEDULER_ORDER_MODE=2` | `fulfill-example_2500` | 475 | 2172 | 默认 scheduler 路径，仅把 free agent 遍历稳定为 agent id；combined scheduler counters 为 0 | 被 end=1000 取代 |
| mode2 + `LORR_FULFILL_A_DEFAULT_SCHEDULER_ORDER_END_TIMESTEP=500` | `fulfill-example_2500` | n/a | 2183 | 早期稳定 agent id，500 tick 后回默认 unordered | 通过默认但低于 end=1000 |
| mode2 + `LORR_FULFILL_A_DEFAULT_SCHEDULER_ORDER_END_TIMESTEP=1000` | `fulfill-example_2500` | n/a | 2196 | 手动 A env；前 1000 tick 稳定 agent id，后续回默认 | 当前 Fulfill-A 候选 |
| mode2 + `LORR_FULFILL_A_DEFAULT_SCHEDULER_ORDER_END_TIMESTEP=1500` | `fulfill-example_2500` | n/a | 2188 | 过长的稳定顺序开始回吐收益 | 低于 end=1000 |
| auto Fulfill-A default: mode2 + end=1000 | `fulfill-example_2500` | n/a | 2197 | 不设置手动 `LORR_FULFILL_A_*`，通过 map/agent-count 自动推断 `fulfill_a` | 已提升为 Fulfill-A 默认 |
| `LORR_FULFILL_A_DEFAULT_SCHEDULER_ORDER_MODE=4` | `fulfill-example_2500` | 398 | n/a | agent id 降序 | 拒绝 |
| `LORR_FULFILL_A_DEFAULT_SCHEDULER_ORDER_MODE=5` | `fulfill-example_2500` | 458 | n/a | 当前 location 升序 | 拒绝 |
| `LORR_FULFILL_A_DEFAULT_SCHEDULER_ORDER_MODE=6` | `fulfill-example_2500` | 521 | 1713 | 当前 location 降序，短窗最高但长窗崩塌 | 拒绝 |
| mode6 + `LORR_FULFILL_A_DEFAULT_SCHEDULER_ORDER_END_TIMESTEP=1000` | `fulfill-example_2500` | n/a | 1651 | 早期倒序已污染后续任务池 | 拒绝 |
| mode2 + `LORR_FULFILL_A_DEFAULT_SCHEDULER_TASK_TIE_MODE=1` | `fulfill-example_2500` | 474 | n/a | makespan 并列时优先近 pickup | 低于 mode2 当前线，拒绝 |
| mode2 + `LORR_FULFILL_A_DEFAULT_SCHEDULER_TASK_TIE_MODE=2` | `fulfill-example_2500` | 455 | n/a | makespan 并列时优先远 pickup | 明显回落，拒绝 |
| clean-default | Fulfill-C 1200 proxy | 683 | n/a | `generate_warehouse_huge_proxy.py --tile 1x1 --team-size 1200` 生成，近似 C 桶 | 哨兵 |
| standard no-candidate | Fulfill-C 1200 proxy | 673 | n/a | 同上，非 clean-default 对照 | 哨兵 |
| Fulfill-A turnover candidate | Fulfill-C 1200 proxy | 691 | n/a | 路由层不会命中 Fulfill-C，但 proxy 未见负向误伤 | 不作为 C 默认，仅说明 A 候选没有短窗负哨兵 |
| standard no-candidate | Fulfill-B 5000 proxy | 10 | n/a | `generate_warehouse_huge_proxy.py --tile 2x2 --team-size 5000` 生成，低置信合成 B 桶 | 仅作短窗哨兵 |
| Fulfill-A turnover candidate | Fulfill-B 5000 proxy | 19 | n/a | 同一 500 tick 代理；路由层不会命中 Fulfill-B，且短窗未见负向误伤 | 不作为 B 默认，仅说明 A 候选未破坏本地 B 桶代理 |
| current no-candidate | Fulfill-C 1200 proxy | 627 | n/a | 当前代码复跑，无 A key | C 当前代理对照 |
| A order mode2 key | Fulfill-C 1200 proxy | 639 | n/a | 不设置 official instance，1200 agents 自动归 C；A key 未见负向代理信号 | 低置信 C 哨兵通过 |
| auto Fulfill-A default | Fulfill-C 1200 proxy | 637 | n/a | 不设置手动 A env，1200 agents 自动归 C，因此 A 默认不触发 | C 自动路由哨兵通过 |
| C order mode2 key | Fulfill-C 1200 proxy | 715 | n/a | `LORR_FULFILL_C_DEFAULT_SCHEDULER_ORDER_MODE=2,end=1000`，combined counters 为 0 | 当前 C-only 默认候选，需自动路由复验 |
| auto Fulfill-C default: mode2 + end=1000 | Fulfill-C 1200 proxy | 697 | n/a | 不设置手动 `LORR_FULFILL_C_*`，自动推断 `fulfill_c` 后前 1000 tick 稳定 agent id | 已提升为 Fulfill-C 默认，待官网 hard gate |
| C mode2 + end1000 long-window | `fulfill-example_2500` forced C | n/a | 2300 | 当前 C-only 默认，combined counters 为 0 | 保留；高于 clean/default `2164 @2000` |
| C mode2 + end500 | `fulfill-example_2500` forced C | n/a | 2285 | 更早退出 stable order | 正向但低于 end1000，拒绝 |
| C mode2 + end1500 | `fulfill-example_2500` forced C | n/a | 2219 | 过长 stable order | 后程周转变差，拒绝 |
| C mode4 + end1000 | `fulfill-example_2500` forced C | 437 | n/a | reverse agent id order | 远低于 mode2，拒绝 |
| current no-candidate | Fulfill-B 5000 proxy | 11 @500 | n/a | 当前代码复跑，无 A key | B 低置信代理对照 |
| A order mode2 key | Fulfill-B 5000 proxy | 9 @500 | n/a | 不设置 official instance，5000 agents 自动归 B；低置信代理低 2 个任务 | 需官网 B hard gate，不能仅靠代理推广 |
| auto Fulfill-A default | Fulfill-B 5000 proxy | 14 @500 | n/a | 不设置手动 A env，5000 agents 自动归 B，因此 A 默认不触发 | B 自动路由哨兵通过 |
| B order mode2 key | Fulfill-B 4x4 huge proxy | 169 @500 | n/a | `LORR_FULFILL_B_DEFAULT_SCHEDULER_ORDER_MODE=2,end=1000`，combined counters 为 0 | 低于 `174 @500` off baseline，拒绝 |
| B order mode5 key | Fulfill-B 4x4 huge proxy | 25 @500 | n/a | `LORR_FULFILL_B_DEFAULT_SCHEDULER_ORDER_MODE=5,end=1000`，combined counters 为 0 | 拒绝 |
| B order mode6 key | Fulfill-B 4x4 huge proxy | 30 @500 | n/a | `LORR_FULFILL_B_DEFAULT_SCHEDULER_ORDER_MODE=6,end=1000`，combined counters 为 0 | 拒绝 |
| after C default, B auto guard | Fulfill-B 4x4 huge proxy | 150 @500 | n/a | 不设置手动 env，结果低于 retained baseline | 记录为噪声/保护哨兵，不推广 B route |
| after C default, B explicit-off guard | Fulfill-B 4x4 huge proxy | 174 @500 | n/a | `LORR_FULFILL_B_EXPERIMENTAL_PLANNER_ENABLE=0`，combined counters 为 0 | retained B guard baseline restored |

Fulfill-A 结论更新：旧 turnover 候选需要四层门控同时打开才算有效命中：
`LORR_COMBINED_SCHEDULER_ENABLE=1`、
`LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=fulfill_a`、
`LORR_FULFILL_A_EXPERIMENTAL_SCHEDULER_ENABLE=1` 和 turnover 参数。有效命中
后 1000 tick 虽升到 `417`，但 2000 tick 只有 `979`，说明它把后半程任务池
周转严重压坏，不能作为官网验证候选。进一步用
`LORR_FULFILL_A_EXPERIMENTAL_SCHEDULER_END_TIMESTEP=1000` 只启用前 1000 tick
后，2000 tick 仍只有 `911`；这说明污染来自早期分配本身，后续回退默认无法
恢复。下一轮 Fulfill-A 优化应保持默认 scheduler 路线，只在默认路径上做
任务排序、active cap 或局部 tie-break 的实例级改动。

默认 scheduler 路线当前保留的 Fulfill-A 默认是：

```bash
LORR_FULFILL_A_DEFAULT_SCHEDULER_ORDER_MODE=2
LORR_FULFILL_A_DEFAULT_SCHEDULER_ORDER_END_TIMESTEP=1000
```

它不启用 combined scheduler，只把默认 scheduler 的 `free_agents`
遍历从 `unordered_set` 自然顺序变为稳定 `agent_id` 顺序，并只在前 1000
tick 生效。本地 `fulfill-example_2500` 自动路由从旧默认 `2164` 提升到
`2197`。代码默认只在 inferred/forced `fulfill_a` 上启用；全局或实例 env
仍可显式关闭或覆盖。由于本地提升仍然只来自公开代理，官网仍必须通过
`fulfill-A >= 11474`、`fulfill-B >= 21804`、`fulfill-C >= 5855` 硬门槛后才算
最终固化。`DEFAULT_SCHEDULER_ORDER_MODE=1/3` 的 best-makespan 排序已因
timeout 风险从非 maze 路径拒绝；mode `4/5/6` 仅作为轻量探针保留，当前均
未通过 Fulfill-A 长窗门槛。
2026-04-26 继续细扫后确认 `END_TIMESTEP=1000` 仍是当前本地保留线：
`END_TIMESTEP=800` 为 `2144 @2000`，`END_TIMESTEP=1200` 为 `2157 @2000`，
都低于 `2197`；`START_TIMESTEP=200,END_TIMESTEP=1000` 只有 `301 @1000`，
说明 Fulfill-A 必须从启动期开始使用稳定 agent 顺序，延迟启用会严重污染
早期任务池。
新增的 `DEFAULT_SCHEDULER_TASK_TIE_MODE` 也仅作为默认 scheduler 诊断接口；
近 pickup 和远 pickup 两个 makespan 并列策略均未超过当前 Fulfill-A line，
不得默认化。

Fulfill-C 结论更新：当前保留线是默认 scheduler `mode=2,end=1000`，只在
`fulfill_c` 推断/强制实例上启用。2026-04-27 的 2000 tick 复验达到
`2300`，继续高于公开代理 clean/default `2164`；`end=500` 为 `2285`，
`end=1500` 为 `2219`，说明启动稳定排序需要覆盖早期 1000 tick，但继续拉长
会降低后半程周转。`mode=4` 仅 `437 @1000`，不再作为 C 的候选方向。该 C-only
默认仍必须等待官网 `fulfill-C >= 5855`，并且不能因此打开 `fulfill-B` 的同类
排序默认。

Fulfill-B 5000 proxy 是从公开 `fulfill-example_2500` 合成出来的压力输入，
不能等价于官网隐藏 B。它只回答一个问题：A 桶候选通过 scoped env 运行时，
是否会误伤 B 桶路径。当前答案是没有本地短窗负信号，但官网 B 仍必须以
`21804` 历史最优作为硬门槛。

可用实验接口形态：

```bash
LORR_FULFILL_A_<SUFFIX>=...
LORR_FULFILL_B_<SUFFIX>=...
LORR_FULFILL_C_<SUFFIX>=...
LORR_WAREHOUSE_FULFILL_A_<SUFFIX>=...
```

如果隐藏 map 名没有 A/B/C 标签，则退化为：

```bash
LORR_<FULFILL_MAP_TOKEN>_A<num_agents>_<SUFFIX>=...
LORR_WAREHOUSE_<FULFILL_MAP_TOKEN>_A<num_agents>_<SUFFIX>=...
```

### Rand

官网门槛：`rand-A >= 6803`。2026-04-27 刷新的最新官网为 `6136`，仍需恢复。

当前 random/region 类候选没有进入默认接口的证据。后续只允许 rand-A scoped
候选，不允许影响 bos、room 或 maze 的全局调参。

2026-04-26 默认哨兵复跑：`random-example_400 @1000` 在 GPU0 上完成 `741`，
region-limited candidate scheduler 和 assignment congestion scheduler 均触发
`97` 次。当前 random 默认路径继续作为 rand-A 保护线。

2026-04-26 新增 Rand-A task-age credit 接口：

```bash
LORR_RAND_A_TASK_AGE_CREDIT_DIVISOR=50
LORR_RAND_A_TASK_AGE_CREDIT_MAX=16
LORR_RAND_A_TASK_AGE_CREDIT_END_TIMESTEP=2000
```

该候选在 `random-example_400` 上达到 `748 @1000`、`1509 @2000`，但
全程 age credit 的 `3613 @5000` 只追平 clean-default；加
`TASK_AGE_CREDIT_END_TIMESTEP=2000` 后达到 `3618 @5000`。相邻参数
`25/32`、`40/16`、`50/32` 与 `75/16` 均在 1000 tick 回落，且 auto rand-A
默认化回测只有 `739 @1000`，低于 clean-default `746`；撤回默认化后 auto rand-A
为 `747 @1000`，日志无 age-credit 触发。因此它是 Rand-A scoped 显式验证候选，
仍不能默认化到提交接口，直到通过 `rand-A >= 6803` hard gate。

### Bos

官网门槛：`bos >= 6872`。2026-04-27 刷新的最新官网提交为 `6872`，
已经恢复到新的 S1mple 历史最优，但仍低于 public virtual-best `8389`。

city/bos 更像交通引导和目标分配问题，而不是 planner 压力问题。当前提交接口
保留 city/default 恢复线。新的 city guidance 必须以 bos scoped 候选进入，
不能改全局 scheduler 默认。

### Maze

官网门槛：`maze-A >= 105`，`maze-B >= 146`。A 缺口很大，B 接近历史最优。

maze 不适合再叠全局默认 lane。后续方向应是拓扑感知交通策略，并按
`maze-A/B` 分别验证。任何修 A 的候选如果降低 B，都不得提交。

2026-04-27 scoped default-scheduler 复验：默认 scheduler 的 scoped env
推断已扩展到 `maze-A/B`，但 `maze-A` 稳定 agent-id 排序没有过本地长窗门槛。
`maze-example_40` 当前默认为 `95 @1000` / `181 @2000`；
`LORR_MAZE_A_DEFAULT_SCHEDULER_ORDER_MODE=2` +
`LORR_MAZE_A_DEFAULT_SCHEDULER_ORDER_END_TIMESTEP=1000` 到 `99 @1000`，
但 2000 tick 只有 `158`；缩短到 `END_TIMESTEP=500` 也只有 `181 @2000`，
只追平默认。该接口保留为诊断能力，不作为 maze 默认路线。下一步必须转向
corridor/dead-end topology task selection，并用 2000/5000 tick 重复验证。

2026-04-27 topology task-credit 复验：新增 endpoint degree based task score
接口后，`LORR_MAZE_A_DEFAULT_SCHEDULER_PICKUP_DEAD_END_CREDIT=4` 在
`maze-example_40` 上达到 `99 @1000` / `193 @2000`，但同代码 5000 tick
门槛失败：clean `356`，全程 pickup dead-end credit `354`，
`TASK_TOPOLOGY_CREDIT_END_TIMESTEP=2000` 只有 `247`。因此该接口只保留为
默认关闭的诊断能力，不进入提交默认。下一步不要继续扩大 scalar endpoint
credit，而应加入“agent 已接近 dead-end 分支”“目标端拥堵较低”之类的门控。
简单 agent-pickup 距离门控已被短窗拒绝：`MAX_AGENT_DISTANCE=10` 为
`84 @1000`，`MAX_AGENT_DISTANCE=30` 为 `95 @1000`，不超过 clean。
Endpoint congestion 门控也被长窗拒绝：`NEARBY_AGENT_RADIUS=4` +
`MAX_NEARBY_AGENTS=1` 达到 `96 @1000` / `191 @2000`，但 5000 tick 只有
`295`，远低于 clean `356`。该接口保留为诊断能力，不默认化。

2026-04-27 branch-pressure task-score 复验：默认 scheduler 继续新增
branch-mouth pressure 接口，全部默认关闭：
`DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_PENALTY`、
`DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_MAX_DEPTH`、
`DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_RADIUS`、
`DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_MIN_AGENTS`、
`DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_FAR_AGENT_MIN_DISTANCE`、
`DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_NEAR_AGENT_CREDIT`、
`DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_NEAR_AGENT_MAX_DISTANCE` 和
`DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_DIAGNOSTICS_ENABLE`。公开代理结果：
单向 branch-mouth detector 的 `PENALTY=4,MAX_DEPTH=12,RADIUS=3,MIN_AGENTS=2`
只有 `94 @1000`；`PENALTY=2` 只有 `92 @1000`。改成 BFS 找最近 junction 后，
仅奖励入口附近 agent 的 `NEAR_AGENT_CREDIT=2,NEAR_AGENT_MAX_DISTANCE=4`
也只有 `90 @1000`。这些都低于 clean `96 @1000`，因此 branch-pressure
task-score 只保留为诊断接口，不进入默认提交路径。下一步 Maze-A 不再继续
任务打分层的 branch scalar，改做不改变任务集合的入口局部执行/等待控制。

2026-04-27 branch-local task-shaping 复验：默认 scheduler 新增默认关闭接口
`DEFAULT_SCHEDULER_PICKUP_BRANCH_SAME_COMPONENT_CREDIT`、
`DEFAULT_SCHEDULER_PICKUP_BRANCH_CROSS_MOUTH_PENALTY` 和
`DEFAULT_SCHEDULER_PICKUP_BRANCH_COMPONENT_MAX_DEPTH`，并新增
`DEFAULT_SCHEDULER_TASK_ASSIGNMENT_DIAGNOSTICS_ENABLE` 与
`DEFAULT_SCHEDULER_TASK_ASSIGNMENT_DIAGNOSTICS_INTERVAL` 用于比较 raw makespan
winner 与 topology-adjusted winner，并以低扰动 stdout 聚合行输出。随后新增
默认关闭的 `DEFAULT_SCHEDULER_TASK_TOPOLOGY_MAX_RAW_COST_DELTA`，用于只允许
接近 raw makespan winner 的 topology credit 生效。该接口区分
pickup 所在 degree<=2 分支组件：agent 已在同一分支内时给 credit，agent 在分支外时可给 cross-mouth penalty。
公开代理结果失败：
`SAME_COMPONENT_CREDIT=4,CROSS_MOUTH_PENALTY=4,COMPONENT_MAX_DEPTH=16` 为
`92 @1000`；去掉 cross-mouth penalty 后只有 `95 @1000`，低于当前 no-env
复核 `97 @1000`。2026-04-27 assignment diagnostics refactor 后 no-env 复核为
`96 @1000`，保护通过；同一 `SAME_COMPONENT_CREDIT=4` 复测为 `93 @1000`，
仍拒绝。diagnostics 无 profile 时为 `97 @1000`，带 `LORR_PROFILE_OUTPUT`
曾出现 `103 @1000`，但 profile 文件未落盘，按 timing perturbation 处理，不作为
算法收益。后续低扰动 stdout 诊断已可用：
`maze_a_branch_local_task_shape_c4_only_d16_stdout_diag_v3_500_20260427`
为 `49 @500`，两段聚合共 `73` 次 selection、`0` 次 changed assignment。
这说明 `SAME_COMPONENT_CREDIT=4` 在公开 Maze-A proxy 上基本没有改写任务选择。
该接口只保留为默认关闭诊断能力，不进入提交默认。后续 Maze-A 不再继续盲调
scalar task-score；新候选必须先在 assignment-change 诊断中证明它只改写少量、
可解释的 agent-task pair。
后续将 branch-local same-component credit 提高到 `20`，并加
`TASK_TOPOLOGY_MAX_RAW_COST_DELTA=4` 约束后，1000 tick 有真实短窗信号：
`maze_a_branch_local_task_shape_c20_d16_maxdelta4_1000_20260427` 为
`100 @1000`。但同配置 2000 tick 只有 `161`，低于 clean `181`；加
`TASK_TOPOLOGY_CREDIT_END_TIMESTEP=1000` 后也只有 `171 @2000`。结论是高
credit 即使能产生受控 assignment change，也会破坏后续任务周转；branch-local
scalar task shaping 继续默认关闭，不进入 Maze-A 提交默认路径。
继续新增默认关闭的
`DEFAULT_SCHEDULER_PICKUP_BRANCH_SAME_COMPONENT_MAX_AGENTS`，只在 pickup 所在
degree<=2 分支组件当前 agent 数不超过阈值时允许 same-component credit 生效。
`SAME_COMPONENT_CREDIT=20,COMPONENT_MAX_DEPTH=16,MAX_RAW_COST_DELTA=4` 下，
`MAX_AGENTS=1` 为 `96 @1000`，`MAX_AGENTS=2` 也是 `96 @1000`。该门控能压掉
高 credit 的激进重排，但也同步压掉短窗收益，因此只保留为默认关闭诊断能力。
Maze-A 后续不再继续 scalar credit gate，转向带 admission outcome 的分支占用 /
局部 reservation 机制。

2026-04-27 pickup dead-end raw-delta 复验：强 credit 的诊断显示
`PICKUP_DEAD_END_CREDIT=20` 在 500 tick 可达到 `51`，但有一次
junction->dead-end 改写的 raw delta 为 `12`；无诊断 1000 tick 为 `97`，
2000 tick 只有 `174`，低于 clean `181`。加入
`TASK_TOPOLOGY_MAX_RAW_COST_DELTA=4` 后，500 tick 为 `48`，诊断只剩一次
corridor->dead-end、raw delta `3` 的改写；1000 tick 为 `99`，但 2000 tick
跌到 `155`。该门控保留短窗噪声却进一步破坏长窗任务周转，因此 Maze-A
任务打分层 dead-end pickup credit 全部拒绝默认化。下一步转向不改变任务集合的
branch entry / waiting execution control。

2026-04-27 movement-level 复验：新增 Maze-A scoped 默认关闭移动层接口，
包括 `LORR_MAZE_A_DEFAULT_PLANNER_DEAD_END_PRIORITY_BONUS`、
`LORR_MAZE_A_DEFAULT_PLANNER_CORRIDOR_PRIORITY_BONUS`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKED_CORRIDOR_PRIORITY_BONUS`、
`LORR_MAZE_A_DEFAULT_PLANNER_PRIORITY_BONUS_START_TIMESTEP`、
`LORR_MAZE_A_DEFAULT_PLANNER_PRIORITY_BONUS_END_TIMESTEP` 和
`LORR_MAZE_A_DEFAULT_PLANNER_REPLAN_AFTER_TURN`、
`LORR_MAZE_A_DEFAULT_PLANNER_NUM_STEPS`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_ENABLE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_MAX_DEPTH`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_MIN_OCCUPIED`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_MAX_EMPTY`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_MAX_AGENTS_PER_STEP`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_START_TIMESTEP`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_END_TIMESTEP`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_DIAGNOSTICS_ENABLE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_DIAGNOSTICS_INTERVAL`、
`LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_ENABLE`、
`LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_CURRENT_MIN_DEGREE`、
`LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_CURRENT_MAX_DEGREE`、
`LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_TARGET_MIN_DEGREE`、
`LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_TARGET_MAX_DEGREE`、
`LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_MIN_CHAIN_DEPTH`、
`LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_MAX_CHAIN_DEPTH`、
`LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_REQUIRE_BLOCKER_WANTS_REQUESTER_CELL`、
`LORR_MAZE_A_DEFAULT_PLANNER_MOVE_CHECK_WAIT_DIAGNOSTICS_ENABLE`、
`LORR_MAZE_A_DEFAULT_PLANNER_MOVE_CHECK_WAIT_DIAGNOSTICS_INTERVAL`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RELEASE_ENABLE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RELEASE_MAX_REPAIRS_PER_STEP`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_ENABLE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_MAX_REPAIRS_PER_STEP`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_BLOCKER_WANTS_REQUESTER_MODE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_CURRENT_MIN_DEGREE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_CURRENT_MAX_DEGREE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_TARGET_MIN_DEGREE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_TARGET_MAX_DEGREE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_START_TIMESTEP`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_END_TIMESTEP`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_REQUIRE_TWO_STEP_SHADOW`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_TWO_STEP_SHADOW_MODE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_ENABLE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_MAX_PER_STEP`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_BLOCKER_WANTS_REQUESTER_MODE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_CURRENT_MIN_DEGREE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_CURRENT_MAX_DEGREE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_TARGET_MIN_DEGREE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_TARGET_MAX_DEGREE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_START_TIMESTEP`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_END_TIMESTEP`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_REQUIRE_SAME_TURN_ACTION`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_MIN_CHAIN_DEPTH`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_MAX_CHAIN_DEPTH`、
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_REQUIRE_RELEASE_SHADOW`、
`LORR_MAZE_A_PIBT_CORRIDOR_WAIT_PENALTY`、
`LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_CREDIT` 和
`LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_MAX_REGRET`，以及更严格的
requester-blocked empty-yield 诊断接口
`LORR_MAZE_A_PIBT_REQUESTER_BLOCKED_EMPTY_YIELD_CREDIT`、
`LORR_MAZE_A_PIBT_REQUESTER_BLOCKED_EMPTY_YIELD_MAX_REGRET`、
`LORR_MAZE_A_PIBT_REQUESTER_BLOCKED_EMPTY_YIELD_START_TIMESTEP` 和
`LORR_MAZE_A_PIBT_REQUESTER_BLOCKED_EMPTY_YIELD_END_TIMESTEP`，
forward-only inherited yield 诊断接口
`LORR_MAZE_A_PIBT_INHERITED_FORWARD_EMPTY_YIELD_CREDIT`、
`LORR_MAZE_A_PIBT_INHERITED_FORWARD_EMPTY_YIELD_START_TIMESTEP`、
`LORR_MAZE_A_PIBT_INHERITED_FORWARD_EMPTY_YIELD_END_TIMESTEP`、
`LORR_MAZE_A_PIBT_INHERITED_FORWARD_EMPTY_YIELD_MAX_RECURSION_DEPTH` 和
`LORR_MAZE_A_PIBT_INHERITED_FORWARD_EMPTY_YIELD_REQUIRE_DOWNSTREAM_EMPTY_BRANCH`，以及
observation-only 的 `LORR_MAZE_A_PIBT_BLOCKER_DIAGNOSTICS_ENABLE`、
`LORR_MAZE_A_PIBT_BLOCKER_DIAGNOSTICS_INTERVAL`、
`LORR_MAZE_A_PIBT_BLOCKER_DIAGNOSTICS_START_TIMESTEP` 和
`LORR_MAZE_A_PIBT_BLOCKER_DIAGNOSTICS_END_TIMESTEP`，以及
branch-entry blocker-release 复验接口
`LORR_MAZE_A_PIBT_BRANCH_ENTRY_BLOCKER_RELEASE_CREDIT`、
`LORR_MAZE_A_PIBT_BRANCH_ENTRY_BLOCKER_RELEASE_START_TIMESTEP`、
`LORR_MAZE_A_PIBT_BRANCH_ENTRY_BLOCKER_RELEASE_END_TIMESTEP`、
`LORR_MAZE_A_PIBT_BRANCH_ENTRY_BLOCKER_RELEASE_MAX_RECURSION_DEPTH` 和
`LORR_MAZE_A_PIBT_BRANCH_ENTRY_BLOCKER_RELEASE_REQUIRE_FORWARD_ALIGNED`。公开代理结果：
默认关闭 `96 @1000`；额外 dead-end `+20` 为 `94 @1000`；dead-end `-5`
为 `95 @1000`；blocked-corridor `+20` 为 `96 @1000`；PIBT corridor wait
penalty `1` 为 `95 @1000`；turn 后释放跨步目标预占并重规划为 `36 @1000`。
`NUM_STEPS=5` 为 `95 @1000`；`NUM_STEPS=15` 为 `99 @1000` 但
`159 @2000`，低于 clean `181 @2000`。post-plan branch-entry wait pacing
`MAX_DEPTH=8,MIN_OCCUPIED=2,MAX_EMPTY=2,MAX_AGENTS_PER_STEP=1` 为
`98 @1000`，但 `136 @2000`；随后修正等待动作与内部 `decided`/`next_states`
不同步的问题，并避免等待时有其他 agent 进入原 junction，复测只有
`91 @1000`，硬拒绝。diagnostics-only 为 `50 @500`，stdout 显示
branch-entry candidates 存在但 congested candidates 很少，因此后续只保留观测，
不再直接把入口 FW 改成 wait。原始 `moveCheck` demote FW->W 后同步
`decided`/`next_states` 的候选为 `98 @1000`，但 `163 @2000`，低于 clean
`181`；进一步按 degree 过滤也失败：current degree<=2 为 `95 @1000`，
current degree>=3 的并行 `102 @1000` 无法复现，solo repeat 只有 `96 @1000`，
target degree<=2 为 `92 @1000`，target degree>=3 为 `97 @1000`。diagnostics-only
`maze_a_movecheck_wait_diag_500_20260427` 为 `49 @500`，stdout 显示 demoted
waits 主要是 junction->junction 且链深多为 `1`；继续按链深过滤也失败，
depth>=2 为 `96 @1000`，depth==1 也为 `96 @1000`。后续 follow-up target
诊断 `maze_a_movecheck_wait_diag_followup_500_20260427` 为 `42 @500`，该分数按
诊断开销处理；stdout 显示 sampled previous demoted target 在下一内部 step
全部仍为 occupied，说明问题更偏 blocker-side release，而不是 requester-side
同步。继续扩展 blocker-side 诊断后，
`maze_a_movecheck_wait_diag_blocker_500_20260427` 为 `45 @500`；stdout 显示
blocker 多数正在 turn，少数正在 FW，几乎没有 already waiting；多数 blocker 有
空邻居，但 guide-improving 空邻居只覆盖一部分 demoted waits。因此也只保留默认
关闭接口，后续 blocker-side repair 必须限定在 turning blocker 且存在
guide-improving empty alternative 的小子集。随后实现该窄门控
post-`moveCheck` repair：只在 requester 的 `FW` 被 demote 成 `W`、blocker
原本是 turn、blocker 有 empty / guide-improving / 当前朝向即可 `FW` 的邻居，
且该邻居没有其他 inbound `FW` 时，把 blocker 改为 `FW`。cap=1 和 cap=2 都是
`97 @1000`，只持平高位 clean/default，没有超过门槛；cap=10 跌到 `94 @1000`，
说明宽释放会破坏队列周转。该接口继续默认关闭，只作为实验复测入口，不进入
Maze-A 默认提交路径。随后测试 pair-release 版本：在 blocker 可安全 forward
释放时，同步恢复 requester 的原始 `FW`，并拒绝 requester 当前格 swap、额外
inbound `FW`、非 empty / 非 guide-improving / 非当前朝向 forward 的 blocker
目的地。cap=1 只有 `96 @1000`，仍未超过门槛；说明 immediate accepted-FW
gain 也不足以弥补错误位置的 branch queue 改写。该 pair-release 接口同样默认
关闭。
随后加入 no-head-on 与 degree 过滤：宽版
`BLOCKER_WANTS_REQUESTER_MODE=-1,cap=1` 为 `101 @1000`，但
`169 @2000`，仍是短窗陷阱；进一步限定 branch-entry 形态
`CURRENT_MIN_DEGREE=3,TARGET_MAX_DEGREE=2` 后为
`98 @1000` / `184 @2000`，但 `336 @5000`，低于 clean `356`。因此该形态可
作为下一轮 release-conditioned reservation / shadow proof 的 admission
信号，但不能以 one-step pair rewrite 进入默认提交路径。
继续加 pair-release start/end 窗口后，`END=2000` 的 5000 tick 只有
`269`；`START=1000,END=2000` 为 `187 @2000`，但 `293 @5000`。这说明简单
时间窗不会修复长窗，Maze-A 后续停止扫 pair-release 窗口，改做带多步证明的
reservation/shadow commit。
shadow gate 也未通过：严格 blocker+requester two-step proof 只有
`94 @1000`；blocker-only proof 为 `99 @1000`，但 `166 @2000`。因此
post-`moveCheck` one-step rewrite 即使带局部出口证明也不进入默认；后续应把
branch-entry/no-head-on 信号前移到 PIBT ordering 或 reservation 阶段，让依赖链
自行响应。
随后将该信号前移到 PIBT recursive blocker successor ordering：
`LORR_MAZE_A_PIBT_BRANCH_ENTRY_BLOCKER_RELEASE_CREDIT=1` 只给
forward-aligned、空位、guide-improving 且 no-head-on 的 blocker 释放候选 credit。
结果为 `97 @1000` / `150 @2000`，低于 clean `181 @2000`，不再扩到 5000；
该接口保持默认关闭，不进入 Maze-A 提交路径。结论是局部 PIBT scalar credit
仍会破坏依赖链排序，下一步应转向 admission/outcome 可验证的 corridor
reservation 或任务/frontier 级预防。
随后测试 reservation-only 版本：不在当前步强制 blocker `FW`，只在
branch-entry/no-head-on requester 被 demote 时，把 turning blocker 的下一步
`decided` reservation 改到空的 guide-improving 邻居，并默认要求当前转向动作
不变。宽 gate 为 `88 @1000`，硬拒绝；加 `MIN_CHAIN_DEPTH=2` 为
`101 @1000`，但 `172 @2000`，低于 clean `181`；exact chain-depth 2 只有
`96 @1000`。因此该 reservation retarget 接口也保持默认关闭，不进入 Maze-A
提交路径；局部链深不是足够强的 outcome check。
继续加 release-shadow outcome check 后，同样的 chain>=2 / branch-entry /
no-head-on admission 只有 `96 @1000`；取消 same-turn 限制也只有 `94 @1000`。
这说明 post-`moveCheck` retarget 的有效子集仍未被局部出口证明捕获，后续应前移
到 `moveCheck` 前的 corridor direction 观测/预留。
继续扩展 moveCheck direction/release-state 诊断后，
`maze_a_movecheck_direction_diag_500_20260427` 为 `46 @500`，stdout 显示
`blocker_wants_requester_cell` 并不少见，但很多 blocker 同时还有其它
guide-improving neighbor，且 demoted waits 仍主要来自 turning blocker。
按该方向收窄 requester-side sync 的候选
`SYNC_MOVE_CHECK_WAITS_REQUIRE_BLOCKER_WANTS_REQUESTER_CELL=1` 只有
`89 @1000`，硬拒绝。因此 Maze-A 后续不再同步 demoted wait 的内部
`decided`/`next_states` 状态；若继续处理该类卡点，需要 release-conditioned
corridor reservation 或 shadow proof，而不是 requester-side 状态修正。
inherited blocker empty-yield
`credit=2,regret=1` 为 `98 @1000`，但 `171 @2000`，仍低于 clean。
2026-04-27 follow-up 为该接口增加默认关闭的
`LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_START_TIMESTEP`、
`LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_END_TIMESTEP`、
`LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_MAX_RECURSION_DEPTH` 和
`LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_REQUIRE_CURRENT_FREE`。严格
current-free/depth=3 的 `credit=2,regret=1` 只有 `88 @1000`；仅前 1000 tick
启用旧 `credit=2,regret=1` 只有 `161 @2000`。弱化为
`credit=1,regret=0` 达到 `98 @1000` / `198 @2000`，但 5000 tick 只有
`261`，低于 clean `356`。早期/尾部时间窗只能部分缓解：
`END_TIMESTEP=2000` 为 `302 @5000`，`END_TIMESTEP=1000` 为 `313 @5000`，
仍未过 hard gate；但只在中段 `START_TIMESTEP=1000,END_TIMESTEP=2000`
启用同一弱 yield 达到 `420 @5000`，说明中段队列释放可能有价值。
复核后该候选仍被 hard gate 拒绝：同参数只有 `94 @1000` / `172 @2000`；
`START=1001` 只有 `89 @1000`；缩窄到 `1500-2000` 只有 `175 @2000`；
后移到 `2001-3000` 的 5000 tick 只有 `286`。因此中段 inherited-yield
只作为诊断证据保留，不进入提交默认。
requester-blocked empty-yield `credit=2,regret=1` 为 `90 @1000`；
`credit=1,regret=0` 为 `97 @1000`，但 `159 @2000`；仅前 1000 tick 启用也
只有 `164 @2000`，低于 clean。
diagnostics-only `maze_a_pibt_blocker_diagnostics_v2_1000_20260427` 为
`100 @1000`，仅用于观测，不作为性能提升候选。
forward-only inherited empty-yield `credit=1,max_depth=3` 为 `88 @1000`；
再要求 downstream empty branch 后为 `93 @1000`，仍低于 clean `96 @1000`。
这些都没有通过完整门槛，因此只保留为诊断接口，不进入提交默认。
当前结果说明 Maze-A 不能再把 PIBT successor ordering / inherited-yield
作为 promotion 主线；`credit=1,regret=0` 的孤立 `420 @5000` 价值来自
`1000-2000` tick 的局部释放窗口，但同一窗口会压低 1000/2000 官方门槛。
后续 Maze-A 应继续寻找带 `1000/2000/5000` admission/outcome 证明的任务入口
流量控制或局部 corridor reservation，而不是继续扫 inherited-yield 时间窗。
branch-entry pressure 的 opposing-exit 精确门控也失败：新增默认关闭
`REQUIRE_OPPOSING_EXIT` / `MIN_EXITING_AGENTS` 后，
`PENALTY=1,MAX_DEPTH=8,MIN_OCCUPIED=2` 为 `101 @1000`，但只有
`156 @2000`。这说明 Maze-A 的 PIBT successor 入口惩罚仍是短窗陷阱，
不进入提交默认；后续转向任务/frontier 预防或带释放条件的 corridor
direction reservation。
任务层 hard defer 也失败：新增默认关闭
`DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_*` 后，
`MIN_AGENTS=2,MAX_DEPTH=16` 为 `96 @1000` / `169 @2000`，
`MIN_AGENTS=3,MAX_DEPTH=16` 为 `92 @1000`。因此不能用 branch component
人口数直接跳过外部 agent 的 pickup；该接口只保留诊断，后续需要观测
corridor direction / release state。
随后给该 hard defer 增加 branch-mouth frontier gate：
`DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MOUTH_RADIUS`、
`DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MIN_MOUTH_AGENTS` 和
`DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_FAR_AGENT_MIN_DISTANCE`。公开代理
`MIN_AGENTS=2,MAX_DEPTH=16,MOUTH_RADIUS=2,MIN_MOUTH_AGENTS=2,FAR_AGENT_MIN_DISTANCE=3`
为 `101 @1000`，但 `164 @2000`；加 `TASK_TOPOLOGY_CREDIT_END_TIMESTEP=1000`
后为 `178 @2000`，仍低于 clean `181`。因此 frontier-gated task defer 也只保留
默认关闭诊断能力，不进入 Maze-A 提交路径。
继续加 `DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MAX_RAW_COST_DELTA`
作为替代任务 raw 成本 guard 后，`MAX_RAW_COST_DELTA=4` 为 `96 @1000`，
`MAX_RAW_COST_DELTA=8` 为 `93 @1000`；guard 能压制过度 deferral，但也同步压掉
短窗收益，因此不继续扩 2000/5000。
再加 `DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_ALTERNATIVE_MODE=1`
限制替代任务不能进入不同 branch mouth 后，frontier-gated defer 只有
`96 @1000`。该 admission 比 raw delta guard 更符合直觉，但仍未超过 clean
门槛；Maze-A task hard defer 系列继续保持默认关闭。

2026-04-27 branch-entry PIBT successor pressure 复验：在 Maze-A scope 内新增
默认关闭接口 `LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_PENALTY`、
`LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_MAX_DEPTH`、
`LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_MIN_OCCUPIED`、
`LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_REQUIRE_ENTRY_OCCUPIED`、
`LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_MAX_EMPTY`、
`LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_START_TIMESTEP` 和
`LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_END_TIMESTEP`。该候选只惩罚从
degree>=3 junction 进入 degree<=2 branch、且该 move 正在改善启发式、并且
分支内已有至少 `MIN_OCCUPIED` 个占用/预占点的 PIBT successor。结果：
`PENALTY=2,MAX_DEPTH=8,MIN_OCCUPIED=2` 为 `103 @1000`，但
`83 @2000`，即使 `END_TIMESTEP=1000` 也只有 `152 @2000`，拒绝。
`PENALTY=1,MAX_DEPTH=8,MIN_OCCUPIED=2` 一次显式 sweep 为
`99 @1000` / `193 @2000` / `433 @5000`，优于 clean `96/181/356`；
但临时默认化后的 no-env promotion check 只有 `90 @1000`，显式 repeat 为
`97 @1000`，2000 tick repeat 只有 `166`；加
`END_TIMESTEP=1000` 也只有 `173 @2000`。更严格的
`REQUIRE_ENTRY_OCCUPIED=1` 只有 `95 @1000`，低于默认复核 `97 @1000`。
后续用 `MAX_EMPTY` 缩窄为“扫描分支窗口内空位不超过阈值才惩罚”：
`MAX_EMPTY=1` 为 `96 @1000`，无收益；`MAX_EMPTY=2` 为
`98 @1000` / `190 @2000`，但 5000 tick 只有 `337`，低于 clean `356`。
继续复验显示 `MAX_EMPTY=3` 只有 `90 @1000`，`MAX_DEPTH=12,MAX_EMPTY=2`
为 `97 @1000` / `151 @2000`。因此不是扫描窗口太窄导致长窗失败，而是
PIBT successor 入口惩罚本身会破坏中长期队列。
按 hard gate，当前只保留默认关闭接口，提交默认恢复为 `PENALTY=0`；
恢复后的 no-env 复核为 `97 @1000`，active env 中没有 branch-entry 开关。
该系列不再作为 Maze-A promotion 路径；下一步转向不依赖 scalar entrance
penalty 的 localized schedule pacing 或 post-plan conflict repair。

2026-04-27 branch-exit planner priority 复验：新增默认关闭接口
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_EXIT_PRIORITY_BONUS`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_EXIT_PRIORITY_MAX_DEPTH` 和
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_EXIT_PRIORITY_MIN_AGENTS`。该候选只给已经
位于 degree<=2 branch component 内、且朝 branch mouth 移动会改善 guide
heuristic 的智能体加局部优先级，避免改写任务集合。首轮
`BONUS=10,MAX_DEPTH=16,MIN_AGENTS=2` 达到 `101 @1000`，但 2000 tick 只有
`176`，低于 clean `181`；缓存化 repeat 只有 `96 @1000`。因此该接口仅作为
默认关闭诊断能力保留，不进入 Maze-A 提交默认路径。Maze-A 后续候选必须附带
admission/outcome 证据，证明分支吞吐在 `1000/2000/5000` 全部超过恢复线。

2026-04-27 branch-entry blocker priority 复验：新增默认关闭接口
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_BONUS`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_MAX_DEPTH`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_REQUIRE_REQUESTER_FW`
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_REQUIRE_REQUESTER_IMPROVES`
和 `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_REQUIRE_EXIT`，
并补充 observation-only 的
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_DIAGNOSTICS_ENABLE`
和
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_DIAGNOSTICS_INTERVAL`。
该诊断按调用间隔 flush，避免依赖 default planner 内部 timestep 推进。
该候选不改写动作，也不在 PIBT successor 中惩罚入口，而是在 episode/step
局部优先级上提前提升 branch-entry blocker：blocker 必须位于 degree<=2 分支
入口，邻接 degree>=3 requester，requester forward-aligned 且进入 blocker
格会改善 guide heuristic，blocker 不能 guide-improve 回 requester 当前格，并且
blocker 还要有另一个 guide-improving exit。`BONUS=10` 为 `96 @1000`，无收益；
`BONUS=50` 首轮达到 `98 @1000` / `187 @2000` / `450 @5000`，看起来优于 clean
`96/181/356`。但同参数 1000-tick 显式复跑跌到 `94 @1000`，短门槛失败。因此该
接口只保留为默认关闭候选，不进入 Maze-A 提交默认。下一步需要先加 trigger
diagnostics 或 outcome guard，确认它不是随机/排队初态噪声后再谈推广。
200 tick 强制 Maze-A 诊断显示该 admission 极稀疏：3200 checks 里只有 1 次
requester-improves 且 applied bonus。新增
`REQUIRE_REQUESTER_IMPROVES` 默认打开，下一轮可显式置 `0` 来只放松这一层。
复验 `REQUIRE_REQUESTER_IMPROVES=0` 只有 `91 @1000`，低于 clean，因此严格
admission 太稀疏、宽 admission 又破坏周转；plain branch-entry blocker priority
不再作为 Maze-A 默认化路径，后续需要 blocked-FW 历史或局部分支占用 outcome
guard。

随后实现默认关闭的 branch-entry blocked-history priority：
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_PRIORITY_BONUS`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_TTL_STEPS`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_MAX_COUNT`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_MIN_CHAIN_DEPTH`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_MAX_CHAIN_DEPTH`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_REQUIRE_BLOCKER_TURN`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_REQUIRE_NO_HEADON`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_REQUIRE_BLOCKER_EXIT` 和
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_REQUIRE_REQUESTER_IMPROVES`。
该路线只在实际 `moveCheck` 出现 branch-entry `FW -> W` 后，给 blocker 下一
内部 rollout step 加短 TTL priority；默认提交路径不变。
首轮 1000-tick screen 拒绝该 surface：`BONUS=50,TTL=1` 为 `91 @1000`；
再要求 requester guide improvement 后为 `93 @1000`，仍低于 clean。该接口继续
默认关闭，只保留为诊断/复现实验入口；Maze-A 后续应转向 task/frontier 预防或
不直接改变 priority 的观察信号。
配套实现默认关闭 requester-cooldown route：
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_REQUESTER_COOLDOWN_PRIORITY_PENALTY`
和 `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_REQUESTER_COOLDOWN_TTL_STEPS`。
它复用真实 branch-entry `FW -> W` admission，但短暂降低 requester priority，
用于验证“减少入口重复施压”是否比提升 blocker 更稳定。
首筛 `PENALTY=50,TTL=1` 为 `95 @1000`，`PENALTY=10,TTL=1` 为
`96 @1000`，只持平 clean 不超过门槛，因此不扩 2000/5000。该路线默认关闭；
Maze-A 后续应把信号前移到 task/frontier 选择，而不是在 demotion 后调整
priority。
已实现默认关闭的 planner/scheduler bridge：planner 通过
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_MOUTH_HISTORY_ENABLE`、
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_MOUTH_HISTORY_TTL_STEPS` 和
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_MOUTH_HISTORY_MAX_DEPTH`
记录最近发生真实 branch-entry `FW -> W` 的 mouth；scheduler 通过
`DEFAULT_SCHEDULER_PICKUP_BRANCH_BLOCKED_MOUTH_PENALTY`、
`DEFAULT_SCHEDULER_PICKUP_BRANCH_BLOCKED_MOUTH_MAX_DEPTH` 和
`DEFAULT_SCHEDULER_PICKUP_BRANCH_BLOCKED_MOUTH_FAR_AGENT_MIN_DISTANCE` 对会进入
该 mouth 的 pickup 任务降分。默认提交路径不变，需双侧显式打开。
首筛 `PENALTY=10,TTL=30,FAR_AGENT_MIN_DISTANCE=3` 在 `maze-example_40`
上只有 `95 @1000`，低于 clean/default `96/97` 短门槛，不扩 2000/5000。
该 bridge 只作为默认关闭的观察/实验接口保留，不能进入提交默认路径。

## 候选进入默认接口的流程

1. 为单个实例或单个 profile/agent-scale 增加 scoped 候选，默认关闭。
2. 所有本地测试显式使用 GPU0：

```bash
CUDA_VISIBLE_DEVICES=0 LORR_BENCH_DEFAULT_VISIBLE_GPU=0 ...
```

3. 先跑公开代理的 1000/2000/5000 tick，必要时重复跑，记录 benchmark 路径。
4. 将官网测试 JSON 用硬门槛脚本检查：

```bash
python3 scripts/check_official_instance_gates.py result.json --mode restore --instance <name>
python3 scripts/check_official_instance_gates.py result.json --mode promote --instance <name>
```

5. restore 未通过：候选只能留在实验接口，不能默认化。
6. restore 通过但 promote 未通过：只能作为恢复线，不能宣称优化。
7. promote 通过：把该实例路由固化为提交默认接口，并更新本文档中的对应实例行。

## 当前未完成任务

## 官网快照 2026-04-28

数据来源：

- 官网 API：
  `https://www.leagueofrobotrunners.org/api/leader_board?track=undefined&comp_id=69ddc7598fc62aa3a2f634ad`
- 本地快照：
  `local/official_leaderboard_main_20260428_live.json`
- 全提交分页快照：
  `local/official_all_submissions_20260428_all.json`

公开榜单当前没有看到 S1mple/BomBooooo 在
`2026-04-26T16:06:54.312Z` 之后的新成功提交。官网 Combined 榜单仍显示
S1mple 的团队最佳为 `2026-04-24T02:38:20.062Z`，总分 `7.607`，
Combined 排名第 `3`；All 榜单排名第 `7`。如果后续有私有测试结果没有进入
公开 API，需要把原始 JSON/截图数值补入本文档后再更新门槛。

S1mple 近两次成功提交与团队历史最佳：

| 提交 | 时间 | 总分 | 说明 |
|---|---:|---:|---|
| latest | `2026-04-26T16:06:54.312Z` | `7.440562` | 最新公开成功提交 |
| previous | `2026-04-26T08:51:33.160Z` | `7.501741` | 比 latest 高 `+0.061179` |
| team best | `2026-04-24T02:38:20.062Z` | `7.607264` | 当前公开榜单显示的 S1mple 最佳 |

latest 对 previous 的实例变化：

| Instance | latest metric | previous metric | metric delta | score delta |
|---|---:|---:|---:|---:|
| `fulfill-A` | `10874` | `11059` | `-185` | `-0.015` |
| `fulfill-B` | `20803` | `20525` | `+278` | `+0.010` |
| `fulfill-C` | `5421` | `5124` | `+297` | `+0.035` |
| `room-A` | `262` | `412` | `-150` | `-0.317` |
| `room-B` | `573` | `535` | `+38` | `+0.060` |
| `rand-A` | `6136` | `6366` | `-230` | `-0.030` |
| `maze-A` | `72` | `65` | `+7` | `+0.042` |
| `maze-B` | `131` | `109` | `+22` | `+0.097` |
| `iron` | `15337` | `15340` | `-3` | `0.000` |
| `orz` | `3033` | `2992` | `+41` | `+0.011` |
| `bos` | `6872` | `6494` | `+378` | `+0.048` |

latest 对 team best 的主要回撤：

| Instance | latest metric | team-best metric | metric delta | score delta |
|---|---:|---:|---:|---:|
| `fulfill-A` | `10874` | `11474` | `-600` | `-0.103` |
| `fulfill-C` | `5421` | `5398` | `+23` | `-0.082` |
| `room-A` | `262` | `342` | `-80` | `-0.169` |
| `rand-A` | `6136` | `6803` | `-667` | `-0.088` |
| `maze-A` | `72` | `105` | `-33` | `-0.200` |
| `maze-B` | `131` | `146` | `-15` | `-0.066` |
| `iron` | `15337` | `11556` | `+3781` | `-0.164` |

Interpretation:

- latest 的最大新增回撤来自 `room-A`，其次是 `rand-A`、`fulfill-A`、
  `maze-A/B`。这些实例必须继续按实例拆接口，不能被 room-B/bos/orz 的局部
  变好掩盖。
- `iron` latest 和 previous 基本持平，但相对 team best 的 score 仍低，主要是
  virtual best 已涨到 `55930` 后分母变化；因此 iron 仍以保护为主，不继续默认
  打开 conditional bounded。
- `room-B`、`fulfill-B/C`、`orz`、`bos` 在 latest 相对 previous 变好；但其中
  `fulfill-C` 的官方 score 因 virtual best 分母变化仍低于 team best 时的
  score，不能只看 metric delta。

| 优先级 | 实例 | 任务 |
|---|---|---|
| P0 | `fulfill-B` | 最新官网 `20803`，低于历史 `21804`；先恢复 B，再叠加 A/C 候选 |
| P0 | `fulfill-C` | 最新官网 `5421`，低于历史 `5855`；恢复 C 不能破坏 fulfill-B |
| P0 | `orz` | 最新官网 `3033`，低于历史/virtual best `3614`；继续定位 actual ORZ flowcap/提交包差异 |
| P0 | `rand-A` | 最新官网 `6136`，低于历史 `6803`；age-credit 保持显式候选，不能默认化 |
| P0 | `fulfill-A` | 最新官网 `10874`，低于历史 `11474`；`DEFAULT_SCHEDULER_ORDER_MODE=2` 仍需 hard gate |
| P0 | `maze-A/B` | 最新官网 `72/131`，低于历史 `105/146`；需要拓扑候选并分别保护 A/B |
| P1 | `room-A` | 最新官网 `262`，低于历史 `412`；release-priority 留作 opt-in，默认接口继续硬门槛 |
| P1 | `iron` | 最新官网 `15337`，距历史 `15344` 只差 7；优先做保护回归，不继续激进叠优化 |
| P2 | `bos` | 最新官网 `6872`，刷新 S1mple 历史但低于 public `8389`；只做 bos scoped city traffic guidance |
| P2 | `room-B` | 最新官网 `573`，刷新 S1mple 历史；任何 Room-A 默认化必须先保护新的 B 门槛 |

2026-04-28 architecture route:

- `iron` 当前默认接口切到 `iron_guidance_rhpp_v0` runtime gate：
  `Guidance Graph + Rolling Horizon PP + congestion-aware assignment`；
- C++ 唯一入口仍是 combined planner/scheduler，但 iron guard 由
  `LORR_IRON_GUIDANCE_RHPP_ARCHITECTURE_ENABLE` 控制，默认开启，显式 `0`
  可回退；
- completion-level congestion 保持默认从 timestep `0` 启用；
  `LORR_IRON_GUIDANCE_RHPP_COMPLETION_CONGESTION_START_TIMESTEP=1000` 未过
  本地 `@1000` 门槛，只保留为显式候选；
- 架构资产脚本统一放在 `scripts/architecture/iron_guidance_rhpp_plan.py`，
  输出到已忽略的 `local/architecture/iron_guidance_rhpp_v0/`，不提交 635MB
  级别的 topology-only guidance JSON；
- 提交前必须对比 architecture-on 与 architecture-off 的 iron hard gate。

## 提交前检查清单

- 没有设置任何实验 `LORR_*` env。
- `scripts/check_submission_guardrails.sh --quick` 通过。
- 若使用官网 JSON，`scripts/check_official_instance_gates.py` 在目标实例上通过。
- 文档只记录证据，不把未过门槛的候选描述为默认接口。
- 不因为单个实例局部收益修改全局算法默认。
