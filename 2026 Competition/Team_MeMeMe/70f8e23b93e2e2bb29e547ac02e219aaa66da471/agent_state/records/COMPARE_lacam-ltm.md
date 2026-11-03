# lacam-ltm(论文版)vs Start-Kit LifelongLaCAM(竞赛版)实现对比

A = `reference/lacam-ltm`(论文官方实现,planner.cpp 2202 行 + headers)
B = `Start-Kit/default_planner/lacam.cpp`(竞赛版,2089 行)
生成:2026-07-07,fresh-eyes 双代码库通读,全部结论带 file:line 引用。

A 的两个论文模式:`REGERT_TRAFFIC`(=7, one-shot)与 `PLANNING_AND_EXECUTION`(=12, windowed)
(planner.hpp:16-30);全部运行时 CLI 可选,无编译期特性开关(CMakeLists.txt:5-10)。
CLI(main.cpp:39-61):`-f` 0-12,`-O` objective,`-r` restart_rate(默认 0.001),
`-p` planning_time ms(默认 1000),`-c` commit_steps(默认 1),`-t` budget。

## 1. LTM 构建与更新语义

**A 记录两路信号**(per-restart scratch:traffic_map.hpp:33-34,182-205):
- **Regret(被拒候选)信号** — learning_regret_value(planner.cpp:1588-1621),每次成功
  config 生成后调用(planner.cpp:1497-1500):对每个 PIBT 实际规划过的 agent,遍历其
  **排序后候选数组中比实际所走更优的全部前缀**,每个记 +1 到 (当前点→被拒候选) 的有向边
  (planner.cpp:1606-1618)。被拒的 wait 进 vertex regret(5 槽 edge_waiting_index,dir4=wait,
  traffic_map.hpp:93-121,186-191)。**不是只记"claim 失败的那一格",是整个更优前缀。**
- **已走信号** — learning_traffic_cost(planner.cpp:1623-1641):执行边 +1,含执行的 wait,
  跳过 goal 处 wait(planner.cpp:1630-1633)。

**消费时机**:仅在 restart/traffic 事件(planner.cpp:680-746,104-116)。record_regret_cost
做**逆流变换**:a→b 的加价 = 反向边 b→a 的 regret + a 点 wait 压力(traffic_map.hpp:278-283),
然后 min-max 归一化到 [0,1](traffic_map.hpp:169-180,286),查询价 = 10×归一化
(scaling_factor=10,traffic_map.hpp:41,229-235)—— 与 B 的 LTM_WMAX=10 同量程。

**A 的 regret 路径没有 decay**:record_regret_cost 收 learning_rate 参数但从不使用
(traffic_map.hpp:259-303);PIBT_regret_flow 全程单调累积。windowed 模式用**精确截断**替代
decay:每个事件按 makespan 进 traffic_cache(planner.cpp:1613-1617,1635-1639),
construct_traffic_from_cache 清零后仅用 ≥ 已提交 timestep 的事件重建(traffic_map.hpp:313-339;
planner.cpp:107-109)—— 即论文的 N_cur 剪枝。

**B**:committed 移动 +1(lacam.cpp:1021-1022);record_blocked 仅记 claim 阻塞
(claim[c]!=-1,lacam.cpp:895),不记 occupied-skip / swap-skip;C18 方向性 wait(带意图的 W
记意图方向 +1,真 stay 不记,lacam.cpp:1023-1029);goal-wait 忽略。逐 plan() 几何衰减,
EMA 条件化(0.3/0.5,lacam.cpp:1417-1422,2018)。
权重:`1 + 10·max(traffic/max, flow_seed/max_f) + contra_w·(traffic[opp]/max)`,
**contra_w 默认 0**(lacam.cpp:688-698,566,1118)。

**裁决**:B 的方向性 wait / decay / EMA 是竞赛适配或改进。B 缺的两个 A 行为可能有用:
(a) **A 记全部被拒前缀**(信号密度远高,8489 机器人图上多数拒绝是 occupancy 不是 claim);
(b) **A 默认按逆流计价**(B 有管道但发货 0;注意 A 的公式是"反向 regret",与 B 在 C17 证伪的
"反向 committed traffic"不是同一实验)。A 的按时间步缓存正是 B 用 decay 近似的精确形式
(B 自己注释承认,lacam.cpp:22-25,1409)。

## 2. LTM 引导如何进入搜索

**A**:PIBT 候选排序用 get_regret_heuristic 替换 D.get(planner.cpp:1841-1860),swap 判定同
(planner.cpp:1994-2002,2078-2111)。它是**逐 agent 的可续跑反向 A\***,边成本 1+regret 价
(guidance_heuristic.hpp:156-233)—— 与 B 的 HTab 同为 RRA\* 思想,但**按 agent(N 张表)不按
goal**,且每次刷新是 **O(N·V) 全清**(guidance_heuristic.hpp:85-100)。
刷新时机:每次 goal 改进 / f-bound 收紧 / 子树外 rewrite / 每 10×(goal_makespan−restart_makespan)
次扩展(planner.cpp:1375-1416,1140-1144,1383-1395);windowed 模式还有 makespan>restart+20 的
**搜索中刷新**(planner.cpp:1471-1479)。距离对 LTM 的滞后 = 至多几百次扩展。

**B**:边权每代重定价(rebuild_edge_costs,lacam.cpp:678-741,1994)—— PIBT 的入边项永远新鲜;
距离项来自逐 goal RRA\* 表 + snapshot 钉扎(lacam.cpp:242-246,410),bg 模式下由 builder 以
0.8×窗口预算对冻结副本重建、**下一个** plan() 才合并(lacam.cpp:1504-1534,1610)——
表滞后 1 至多个窗口(table_age,lacam.cpp:518,1536-1537)。

**裁决**:A 的急切全清在 8489 机器人 + 1s 窗口下不可负担(竞赛适配正当);B 的逐 goal 共享 +
epoch 重置 + 快照钉扎是**严格更可扩展的架构**(B 优于 A)。

## 3. Anytime 循环与搜索树复用

**A one-shot**:每个 incumbent 把解路径节点入 restart_heap,键 =
current_make_span / goal_make_span —— **两操作数皆 uint,整数除法,非 goal 节点恒为 0
(planner.cpp:708-710,BUG)**;select_restart_node 弹堆、跳过 f>incumbent 的、OPEN 重置为单节点、
key+heap.size() 回推轮换(planner.cpp:501-538);clean_constraint 清低层树并**按当前 LTM 距离
重排该节点的 agent 顺序**(planner.cpp:540-550;planner.hpp:104-127)。EXPLORED 全程存活,
重复 config 走 rewrite 重挂父。

**A windowed**:EXPLORED 跨全部窗口持久(planner.cpp:1195-1196);提交成功则 OPEN 重置为已提交
配置节点(planner.cpp:1053-1059),失败则 commit waits 并继续原搜索(planner.cpp:1216-1221);
H_goal(anytime 上界)跨窗口延续;重启时 LTM 从已提交 makespan 起精确重建。守卫:仅回推祖先链
经过已提交配置的 rewrite 节点(planner.cpp:1129-1145)。

**B**:每代从 env->start_states 全新根潜(lacam.cpp:1882-1898),arena/explored 均为每潜局部——
**代与代之间、窗口之间树零复用**。跨窗口只延续 traffic/edge_cost/htabs/prio/EMA。
**裁决**:A 的持久树 + restart 选择是 B 缺的真实能力;但 B 的短时域(H≈num_steps+10)与 lifelong
目标变化会缩水其价值;更便宜的移植是**保留最优链后缀做热启动潜水**。

## 4. LaCAM* 特性

**A** 是完整 LaCAM*:config 键控 EXPLORED、rewrite 做改进 g 的 Dijkstra 传播 + 重挂父 + OPEN 回推
(planner.cpp:1643-1687)、goal 改进触发 traffic 优化、随机重启率 0.001、f-bound 剪枝、穷举低层
约束树(LNode,planner.cpp:1721-1731)。目标:none/makespan/sum-of-loss。
**B** 有意全部砍掉(lacam.cpp:19-22 自述):无 rewrite/重扩展/约束树,DFS 栈 + 每节点
MAX_NODE_TRIES=8 随机重试(lacam.cpp:74,1731-1738),重复子直接删。目标:LLLG UnreachedCount。

## 5. PIBT 内部

**A**:优先级 D.get(i,C[i])/N 初始化、离 goal +1 / 到 goal 分数重置(planner.cpp:38-50);候选排序
= LTM 距离 + 每点随机 tie-break;**显式 swap 操作**(pusher/puller 检测 + 偏好反转,
planner.cpp:1901-1912,1950-2172);优先级继承。无朝向、无跨步预约。
**B**:旋转感知排序 = 转向 tick(0/1/2) + 入边价 + 后继 (cell,ori) 状态 h;stay = stay_price + h
(lacam.cpp:861-874);0.0125 近平局带 → 面朝格偏好 → RNG(lacam.cpp:881-889);phase0 重申请
旋转中 agent 的已提交格(lacam.cpp:929-937);causal PIBT + claim/occupied/anti-swap +
kit 语义 move_check 级联(lacam.cpp:917-956)。B 无 A 式 swap —— 旋转代价(每次 swap ≥2 转)
改变了收益计算;move_check + 重试已覆盖崩溃场景。

## 6. 窗口提交机制

**A**:每窗预算 = planning_time×commit_steps 追加到滚动 deadline(planner.cpp:1211-1214);
从返回节点回溯提交恰好 commit_steps 个配置;失败提交 waits 并继续同一搜索。搜索深度无界
(规划到 one-shot goal,窗口只限时间)。
**B**:窗口尺寸来自 kit(num_steps 公式,src/MAPFPlanner.cpp:37),搜索时域 H=num_steps+10,
只发射 num_steps 前缀;硬截止 time_limit−15ms;空结果回退默认 planner(lacam.cpp:2059-2070)。

## 7. 移植候选(按预期价值排序)与反向差集

**A 有 B 无(候选进下个 RUN):**
1. **全被拒候选前缀 regret 记录**(planner.cpp:1588-1621)—— B 只记 claim 阻塞;逐 PIBT 调用
   O(1) 额外成本,大图上信号密度质变(多数拒绝是 occupancy)。
2. **逆流计价为默认公式**(traffic_map.hpp:278-283)—— B 管道齐备(contra_w/opp_index),
   一个 env 变量的实验;注意与 C17 证伪的不是同一公式(A 用反向 regret,C17 用反向 committed)。
3. **精确时间索引截断(N_cur 剪枝)替代几何 decay**(traffic_map.hpp:313-339)—— 8489 机器人
   内存是风险;近 2 窗口环形缓冲足够。
4. **代间按 live LTM 距离重排 agent 顺序**(planner.hpp:104-127)—— B 每 call 定序一次
   (lacam.cpp:1664-1671);代间重排近乎免费,是 A 让重启探索不同区域的机制。
5. **LaCAM* rewrite/重挂父 + 跨窗口持久树** —— 算法差距最大、移植最贵(CITY 规模 CNode 内存
   即 B 当初砍它的原因;B 头注自称"upgrade path")。
6. **搜索前 LTM 预热模拟**(simulate_traffic_map,planner.cpp:808-904)—— 低优先级,B 的
   事件驱动代已近似。
7. 不值得移植:A 的 FW guide-path 模式(B 已有 kit flow seeding/bgflow 且实测饥饿);A 的
   逐 agent 表 + O(N·V) 重置(被 B 的逐 goal epoch 表严格支配)。

**A 中作者应知的 bug(勿移植):**
- restart_heap 键 uint/uint 整数除法 → 非 goal 节点恒 0(planner.cpp:708-710)——
  论文的"归一化深度"键实际退化,排序由堆序 + 回推增量决定;
- record_regret_cost 的 learning_rate 参数从未使用(traffic_map.hpp:259)—— 死旋钮;
- 每次 solve 无条件导出 instance_starts_goals.csv(planner.cpp:1572)。

**B 有 A 无(竞赛适配,勿在论文代码里找):** 旋转升维状态/启发式 + 转向税;commit 预约 +
move_check kit 语义;逐 goal 共享 RRA* 表 + epoch O(1) 重置 + body 池;逐表 snapshot shared_ptr;
后台 builder 线程(双缓冲/分块/0.8×预算);截止限界冷查询(COLDBOUND);可负担性门控重置 +
漂移阈值;EMA 条件化 decay;表淘汰 + 节点 arena 内存预算;lifelong 目标/优先级延续、errand
链(C33)、flow seeding、默认 planner 回退、全套 env 旋钮面。
