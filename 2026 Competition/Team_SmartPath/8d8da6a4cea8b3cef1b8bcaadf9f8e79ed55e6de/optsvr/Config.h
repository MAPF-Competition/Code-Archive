// optsvr/Config.h — 编译期默认参数
#pragma once

namespace optsvr {

// ═══════════════════════════════════════════════════════════════════
// 全局控制
// ═══════════════════════════════════════════════════════════════════
constexpr bool  SKIP_TEST       = false;  // 默认不跳过（MapTuner 按地图类型设为 true）
constexpr int   DEBUG_LEVEL     = 0;       // 0=静默, 1=概要, 2=细节
constexpr int   NUM_THREADS     = 0;       // 0=自动检测
constexpr bool  OPT_TIMING_TRACE = false;  // 每个规划周期输出 schedule/guide/pibt 耗时
constexpr bool  SCHEDULE_FALLBACK_ENABLED = true; // scheduler 超时/未匹配时是否顺序补齐任务

// ═══════════════════════════════════════════════════════════════════
// 模块选择
// ═══════════════════════════════════════════════════════════════════
// Scheduler: 0=Default, 1=GreedyHeap, 2=DHSchedule, 3=GameOpt, 4=TaskMatch, 5=DHFULLSchedule, 6=OptMazeSchedule, 7=OptRoom, 8=GameBalanceOpt, 9=MazeOptScheduler(MAZEOpt默认schedule), 10=IronZone, 11=RandomRouteLoad, 13=HardWarehouseScheduler
constexpr int   SCHEDULE_MODE   = 2;
// Executor:  0=Default(官方), 1=Origin(MCP跟随链), 2=Hybrid, 3=DHExecutor(TPG+临时穿越), 4=RoomOptExecutor(连续STOP截断), 5=RoomExecutor(Room专用TPG), 6=GameExecutor(Game专用:对流检测+截断), 7=IncrementalTpgExecutor(物理重建增量TPG), 8=ConservativeIncrementalTpgExecutor(9f9bf33保守版), 9=WarehousePlatoonExecutor, 10=IronPlatoonExecutor, 11=GamePlatoonExecutor, 12=RandomExecutor(random专用), 13=BosExecutor(BOS platoon/headway)
constexpr int   EXECUTOR_MODE   = 3;
// Planner:   0=Default, 1=FlowDecay, 2=GameOpt, 3=TurnAware, 4=EPIBT(轻量turn-cost), 5=IdleYield(空闲让路), 6=RoomPlanner(Room专用PIBT), 7=RoomTidalPlanner(Room潮汐门控), 8=MazeTidalPlanner(MAZEOpt默认planner封装), 10=RandomFlowEPIBT, 11=TestUsefulFlowDecay, 12=IronFlowDecay, 13=HardWarehouseFlowDecay, 14=LacamPIBT, 15=GameRegionDecomp, 16=GameDirectionalPlanner, 17=IronWindowFlow, 18=GameWindowFlow, 19=RandomShortFirstEPIBT, 30=FlowDecayGuideRepairPibtReserveBosHighwayV1, 51=RandomFlowEPIBTFW2LocalRepair (mode10 + turn_mult=0.5 + FW最多2轮 + 局部动作序列修复)
constexpr int   PLANNER_MODE    = 11;


// ═══════════════════════════════════════════════════════════════════
// GreedyHeap 专属（SCHEDULE_MODE=1）
// ═══════════════════════════════════════════════════════════════════
constexpr int   HEAP_REBUILD_PCT    = 45;      // rebuild 占时间预算百分比
constexpr int   HEAP_LNS_PCT        = 10;      // LNS 优化百分比
constexpr int   HEAP_SORT_K         = 500;     // 排序前 K 个候选
constexpr float HEAP_MAX_ASSIGN     = 1.0f;    // 分配比例（0.0~1.0, 1.0=全部分配, 0.4=只分配40%的agent）
constexpr int   HEAP_AGENT_RATIO_MODE = 0;     // 0=按agent ID截断(兼容), 1=GreedyHeap按匹配优度取前K
constexpr bool  HEAP_TASK_FILTER_ENABLED = false; // mode=1: 先按最近agent距离裁剪过多free tasks
constexpr float HEAP_TASK_FILTER_REDUNDANCY_PCT = 40.0f; // agent数之外额外保留的任务百分比
constexpr int   HEAP_TASK_FILTER_LENGTH_SLACK = 10; // 剩余任务长度 <= 近任务均长+slack 才保留
constexpr float HEAP_IDLE_PARKING_RATIO = 0.0f; // mode=1: park this ratio of agents at outer cells and never assign tasks
constexpr int   HEAP_IDLE_PARKING_SEED  = 20260627; // deterministic random seed for parked agents/goals
constexpr int   HEAP_IDLE_PARKING_RING  = 0;    // outer free-cell band; 0=outermost ring only, expands if blocked
constexpr int   HEAP_DIST_DECAY_INTERVAL_STEPS = 0;   // 0=关闭；N步后一次性衰减dist_to_start权重
constexpr float HEAP_DIST_DECAY_FACTOR = 1.0f;         // 触发后乘一次的系数
constexpr float HEAP_DIST_DECAY_MAX_ASSIGN = 1.0f;     // 触发后限制总分配agent比例；1.0=关闭

// ═══════════════════════════════════════════════════════════════════
// TaskMatch 专属（SCHEDULE_MODE=4）
// ═══════════════════════════════════════════════════════════════════
constexpr int   SCORE_MODE          = 5;       // 打分公式：5 = 5*dist + task_len
constexpr int   CANDIDATE_TOPK      = 50;      // 大规模 TopK 候选数
constexpr float DIFFICULTY_WEIGHT   = 0.0f;    // score_mode=3 难度权重
constexpr float CONGESTION_DECAY    = 0.0f;    // 拥塞衰减（需 USE_HISTORY=true）
constexpr int   CONGESTION_GRID_CELL   = 4;    // 拥塞网格粒度
constexpr int   CONGESTION_GRID_RADIUS = 1;    // 拥塞查询邻域半径
constexpr bool  CONGESTION_USE_HISTORY = false; // true=衰减累积, false=每步清零重算

// ═══════════════════════════════════════════════════════════════════
// GreedyHeap/TaskMatch 共用（SCHEDULE_MODE=1 或 4）
// ═══════════════════════════════════════════════════════════════════
constexpr float HEAP_DIST_WEIGHT    = 5.0f;    // dist_to_start 权重
constexpr bool  REASSIGN_ENABLED    = true;    // 重分配未打开任务
constexpr float REASSIGN_KEEP_BIAS  = 6.0f;    // 重分配原配对偏好
constexpr int   REASSIGN_MIN_DIST   = 10;      // 距离保护阈值

// ═══════════════════════════════════════════════════════════════════
// RandomRouteLoad 专属（SCHEDULE_MODE=11）
// 沿途 future-load 软惩罚。默认权重为 0，便于显式 ablation。
// ═══════════════════════════════════════════════════════════════════
constexpr float RANDOM_ROUTE_LOAD_WEIGHT      = 0.0f;  // 任务 route-load 额外代价权重
constexpr int   RANDOM_ROUTE_LOAD_BATCH_SIZE  = 64;    // 每批确认的匹配数
constexpr int   RANDOM_ROUTE_LOAD_GRID_CELL   = 4;     // random 64x64 -> 16x16 粗网格
constexpr int   RANDOM_ROUTE_LOAD_TIGHT_SLACK = 4;     // 近似最短路走廊的满权 extra
constexpr int   RANDOM_ROUTE_LOAD_LOOSE_SLACK = 12;    // 走廊外沿 extra，线性衰减到 0
constexpr float RANDOM_ROUTE_LOAD_DECAY       = 0.02f; // 后续段载入 future-load 的衰减
constexpr bool  RANDOM_ROUTE_LOAD_LENGTH_WEIGHTED_WRITE = true;  // future-load 写入乘以段长
constexpr float RANDOM_ROUTE_LOAD_WRITE_LENGTH_SCALE = 0.01f;     // 段长写入缩放，保持惩罚量级可控
constexpr bool  RANDOM_ROUTE_LOAD_DYNAMIC_SHORTEST = false;       // 每个batch按当前负载重算zone级最短路
constexpr float RANDOM_ROUTE_LOAD_DYNAMIC_PATH_WEIGHT = 0.1f;      // 动态最短路中 route-load 权重乘子
constexpr bool  RANDOM_ROUTE_LOAD_CAPACITY_NORM = true;            // 按 zone 可通行比例放大窄区 route-load
constexpr float RANDOM_ROUTE_LOAD_MIN_VALID_RATIO = 0.10f;         // valid_ratio 下限，避免极窄区惩罚爆炸

// ═══════════════════════════════════════════════════════════════════
// GameOpt 专属（SCHEDULE_MODE=3）— 与 mode=1/4 完全独立
// ═══════════════════════════════════════════════════════════════════
// 旧版 GreedyHeapMatcher 参数（保留兼容）
constexpr float GAME_DIST_WEIGHT    = 16.0f;   // dist_to_start 权重
constexpr int   GAME_REBUILD_PCT    = 45;      // rebuild 占时间预算百分比
constexpr int   GAME_LNS_PCT        = 10;      // LNS 优化百分比
constexpr int   GAME_SORT_K         = 300;     // 排序前 K 个候选（R7最优）
constexpr bool  GAME_REASSIGN       = true;    // 重分配未打开任务
constexpr float GAME_KEEP_BIAS      = 10.0f;   // 重分配原配对偏好
constexpr int   GAME_MIN_DIST       = 10;      // 距离保护阈值
constexpr float GAME_CONG_DECAY     = 0.9f;    // 拥塞衰减
constexpr int   GAME_GRID_CELL      = 4;       // 拥塞网格粒度
constexpr int   GAME_GRID_RADIUS    = 1;       // 拥塞查询邻域半径
constexpr float GAME_CONG_WEIGHT    = 0.0f;    // 拥塞惩罚权重（0=关闭）
constexpr float GAME_DIST_POW       = 0.7f;    // 距离指数（R5-R7最优: 非线性打分）
constexpr float GAME_DEST_CONG_WEIGHT = 0.0f;  // 目的地拥塞惩罚权重（0=关闭）
constexpr float GAME_DEST_CONG_CAP  = 0.0f;    // 目的地负载上限（0=关闭cap模式，>0=超限指数惩罚）
constexpr float GAME_AGE_WEIGHT     = 0.0f;    // Task Age 饥饿度权重（0=关闭）
constexpr float GAME_COMP_WEIGHT    = 0.0f;    // Completion Potential 完成概率权重（0=关闭）
constexpr int   GAME_TOTAL_STEPS    = 5000;    // 总仿真步数（用于 completion 计算）
constexpr float GAME_ASSIGN_RATIO   = 1.0f;    // 部分分配比例（0.0~1.0, 1.0=全部分配）
constexpr int   GAME_IDLE_DIST      = 0;       // 空闲距离阈值（agent到最近task超过此距离不分配, 0=关闭）

// ═══════════════════════════════════════════════════════════════════
// GameBalanceOpt 专属（SCHEDULE_MODE=8）— 中心线调度器参数
// ═══════════════════════════════════════════════════════════════════
constexpr int   GAME_ZONE_HARD_CAP  = 15;      // zone 热区密度阈值
constexpr int   GAME_EXEMPT_MAIN    = 23;      // Layer1 main zone 豁免阈值
constexpr int   GAME_DENSITY_CAP    = 100;     // 默认打分中密度上限
constexpr int   GAME_DIR_THRESHOLD  = 10;      // 方向锁最低 agent 数
constexpr int   GAME_ROUTE_PENALTY  = 20;      // 密度惩罚起始阈值
constexpr int   GAME_DISTANCE_SCORE_MODE = 0;  // 0=1/(dist+1), 1=-dist+future-flow软惩罚, 3=mode1评分+并行堆分配
constexpr float GAME_PICKUP_WEIGHT  = 1.0f;    // agent到下一errand第一段距离打分权重
constexpr bool  GAME_USE_BFS_DISTANCE = true;  // mode=8: 打分距离优先使用预处理HeuristicMatrix BFS
constexpr float GAME_FLOW_SOFT_PENALTY_BASE = 10.0f; // mode1/3: future-flow达到70% cap时的基础扣分
constexpr int   GAME_GLOBAL_CAND_TOPK = 16;    // mode3: 每个agent保留的候选数
constexpr int   GAME_GLOBAL_MAX_TASK_SCAN = 50; // mode3: 每个近zone按纯距离粗筛后，最多进入完整评分的任务数
constexpr float GAME_FLOW_SOFT_OVER_CAP_GROWTH = 1.20f; // flow/cap>1后线性惩罚的斜率系数
constexpr bool  GAME_SHORT_TASK_THROTTLE = false; // 按长度五等分，限制最短两档在并发工作集中的占比
constexpr int   GAME_SHORT_TASK_TEST_TICKS = 40000; // 本轮测试总tick，用于计算最终全开时间
constexpr int   GAME_SHORT_TASK_FINAL_OPEN_TICKS = 10000; // 最后N tick关闭短任务门控
constexpr float GAME_SHORT_TASK_RELEASE_RATIO = 0.20f; // 每个长度档的目标完成份额；据平均长度换算在途目标
constexpr bool  GAME_IDLE_GLOBAL_MATCH = false; // mode3: 长期闲置agent启用全局zone兜底匹配
constexpr int   GAME_IDLE_GLOBAL_TICKS = 500;   // 连续未分配达到此仿真tick数后触发兜底
constexpr int   GAME_IDLE_GLOBAL_MAX_AGENTS = 64; // 每轮最多进入全局兜底的agent数
constexpr bool  GAME_SCORE_EXEMPT_ENABLED = false; // mode=8: 启用Layer1/2/3豁免打分
constexpr int   GAME_EX_MAIN_CAP   = 35;       // Layer3 逃逸豁免主区上限
constexpr int   GAME_EX_NONMAIN_CAP = 80;      // Layer3 逃逸豁免非主区上限
constexpr float GAME_BAL_ASSIGN_RATIO = 1.0f;  // mode=8 分配比例（0.0~1.0, 1.0=不限制）
constexpr bool  GAME_SKIP_CHANNEL_ERRANDS = false; // mode16: 任务任一errand在ORZ通道标注格上则屏蔽
constexpr bool  GAME_DIR_FLOW_ENABLED = false; // mode16: 开启主线zone双方向future-flow限流
constexpr bool  GAME_DIR_FLOW_HARD_FILTER = true; // mode16: 达到local cap时是否硬过滤任务
constexpr int   GAME_DIR_FLOW_CAP  = 64;       // mode16: 每个主线zone单方向future-flow上限
constexpr int   GAME_DIR_FLOW_GAP  = 24;       // mode16: 单方向相对反向超出此差值也限流(0=仅按CAP)
constexpr float GAME_DIR_FLOW_DECAY = 0.95f;   // mode16: future-flow沿route每前进一个zone的衰减系数
constexpr int   GAME_DIR_FLOW_ZONE_HORIZON = 15; // mode16: 仅前N个zone参与限流和future-flow
constexpr float GAME_DIR_FLOW_HORIZON_EXEMPT_RATIO = 0.2f; // mode16: horizon外独立流量池上限占cap的比例
constexpr bool  GAME_DIR_FLOW_DYNAMIC_CAP = false; // mode16: 按最近窗口busy-agent停滞格占比动态调整zone cap
constexpr int   GAME_DIR_FLOW_DYNAMIC_CAP_WINDOW = 500; // 动态cap停滞密度窗口(tick)
constexpr int   GAME_DIR_FLOW_DYNAMIC_CAP_INTERVAL = 200; // 动态cap更新周期(tick)
constexpr float GAME_DIR_FLOW_DYNAMIC_CAP_LOW = 0.01f; // 低于此停滞格占比且有需求时扩容
constexpr float GAME_DIR_FLOW_DYNAMIC_CAP_HIGH = 0.03f; // 高于此停滞格占比时缩容
constexpr float GAME_DIR_FLOW_DYNAMIC_CAP_INC = 5.0f; // 健康窗口每次增加的cap
constexpr float GAME_DIR_FLOW_DYNAMIC_CAP_DEC = 0.95f; // 拥堵窗口cap乘数
constexpr float GAME_DIR_FLOW_DYNAMIC_CAP_MIN_RATIO = 0.50f; // 相对基础cap下限
constexpr float GAME_DIR_FLOW_DYNAMIC_CAP_MAX_RATIO = 1.40f; // 相对基础cap上限
constexpr bool  GAME_DIR_FLOW_RANDOM_SHORTEST = true; // mode16: 写入future-flow时随机选择一条zone级最短路
constexpr bool  GAME_HIGHWAY_ENABLED = true; // mode16: ORZ highway总开关；关闭时保留direct-BFS PIBT但不使用轨道方向策略
constexpr bool  GAME_HEURISTIC_HARD_DIRECTION = false; // mode16: 全局HeuristicMatrix BFS按ORZ硬方向删边
constexpr bool  GAME_GUIDE_PATH_ENABLED = true; // mode16: 0=PIBT直接使用有向BFS矩阵，1=使用guide path/flow
// Game rolling-window guide planner (PLANNER_MODE=18).
constexpr int   GAME_GUIDE_WINDOW_LEN = 50;
constexpr float GAME_GUIDE_WINDOW_DECAY = 0.90f;
constexpr int   GAME_GUIDE_WINDOW_SCALE = 100;       // fixed point, two decimals
constexpr int   GAME_GUIDE_WINDOW_STALL_START = 30;  // real simulator wait ticks
constexpr int   GAME_GUIDE_WINDOW_WAIT_PENALTY = 2;
constexpr int   GAME_GUIDE_WINDOW_BLOCK_PENALTY = 3;
constexpr int   GAME_GUIDE_WINDOW_BLOCK_RADIUS = 2;
constexpr int   GAME_GUIDE_WINDOW_EXPANSION_CAP = 256; // per-agent bounded A* expansions; 0=unlimited
constexpr bool  GAME_IDLE_HIGHWAY_RELOCATE = true; // mode16: free agent在ORZ highway上时路由到附近非highway位置
constexpr bool  GAME_SCHED_DIAG = false;       // mode=8: 输出任务分配过滤原因诊断
constexpr int   GAME_SCHED_DIAG_INTERVAL = 100; // 诊断输出间隔
constexpr bool  GAME_REGION_MATCH = false;      // mode=8: 先判定agent->task区域，再在区域内选task
constexpr int   GAME_REGION_FLOW_BATCH = 64;    // 区域匹配时，每批新增分配后更新future-flow
constexpr bool  GAME_PREFILTER_CAPACITY = true; // 全局prefilter是否按动态capacity/density筛任务
// EXECUTOR_MODE=11 才生效：0=关闭跟车，1=ORZ唯一方向核心格，2=全部ORZ forbid格，3=全图直线跟车实验。
constexpr int   GAME_PLATOON_SCOPE = 1;

// ---- 已验证有效: PIBT 逆流惩罚 ----
constexpr bool  GAME_PIBT_COUNTER_FLOW = true;   // (IDEA3+4最优)
constexpr int   GAME_COUNTER_FLOW_COST = 20;     // 逆流额外代价 (cost=20最优)

// ---- 已验证有效: 紧迫度优先级（最后一公里加速）----
constexpr bool  GAME_URGENCY_PRIORITY  = true;   // 默认启用 (+3~5%)
constexpr float GAME_URGENCY_WEIGHT    = 10.0f;  // weight=10 最优
constexpr int   GAME_URGENCY_THRESHOLD = 50;     // thresh=50 最优

constexpr int   GAME_SEARCH_RADIUS     = 1;      // 默认搜索半径(zh_dist)

// ═══════════════════════════════════════════════════════════════════
// IronZone 专属（SCHEDULE_MODE=10）
// 大图低密度物流调度：按粗 zone 控制本地候选，减少跨图追任务。
// ═══════════════════════════════════════════════════════════════════
constexpr int   IRON_ZONE_ROWS       = 19;
constexpr int   IRON_ZONE_COLS       = 18;
constexpr int   IRON_MAX_RADIUS      = 1;
constexpr float IRON_DIST_WEIGHT     = 1.8f;
constexpr float IRON_TASK_LEN_WEIGHT = 1.25f;
constexpr int   IRON_LONG_TASK_TH    = 1250;
constexpr int   IRON_STATS_INTERVAL  = 10;
constexpr float IRON_DYNAMIC_DIST_WEIGHT = 0.0f; // >0: free agent较少时使用的pickup权重
constexpr int   IRON_DYNAMIC_DIST_FREE_AGENT_TH = 1000;
constexpr int   IRON_PICKUP_TAIL_START = -1;     // >=0: 超过此pickup距离后加线性惩罚
constexpr float IRON_PICKUP_TAIL_WEIGHT = 0.0f;
constexpr bool  IRON_GLOBAL_PAIR_HEAP = false;   // 增量阶段全局agent-task pair贪心
constexpr int   IRON_GLOBAL_PAIR_MAX_AGENTS = 1000;
constexpr int   IRON_GLOBAL_PAIR_AGENT_TOPK = 0; // 0=全候选；>0=每个agent仅提交score最优的K个pair
constexpr int   IRON_GLOBAL_PAIR_TASK_TOPK = 0;  // 0=关闭；>0=每个task仅提交score最优的K个agent
constexpr bool  IRON_PAIR_LNS_ENABLED = false;
constexpr int   IRON_PAIR_LNS_PCT = 5;            // scheduler时间预算百分比
constexpr int   IRON_PAIR_LNS_MIN_DIST = 20;       // 覆盖多action提交期间可能前进的距离
constexpr float IRON_PAIR_LNS_MIN_IMPROVE = 12.0f; // 换任务至少降低的总score
constexpr int   IRON_PAIR_LNS_MAX_ADJUSTED_AGENTS = 20; // 每轮最多改变目标的agent数
constexpr bool  IRON_GUIDE_FLOW_ENABLED = true;    // mode12: 0=PIBT使用预处理矩阵/Manhattan, 1=guide A* + Frank-Wolfe
// Iron rolling-window guide planner (PLANNER_MODE=17).
constexpr int   IRON_GUIDE_WINDOW_LEN = 50;          // 每次A*最多生成的guide步数
constexpr int   IRON_GUIDE_WINDOW_STALL_START = 30;  // 连续无位移/转向达到此tick后开始避堵
constexpr int   IRON_GUIDE_WINDOW_WAIT_PENALTY = 2;  // stalled agent原地等待的附加代价
constexpr int   IRON_GUIDE_WINDOW_BLOCK_PENALTY = 3; // stalled cell及邻域的基础软惩罚
constexpr int   IRON_GUIDE_WINDOW_BLOCK_RADIUS = 2;  // 堵点惩罚扩散半径

// ═══════════════════════════════════════════════════════════════════
// Iron highway direction constraints（manual annotation based）
// ═══════════════════════════════════════════════════════════════════
constexpr int   IRON_HIGHWAY_ENABLED       = 1;       // 0=关闭, 1=开启
constexpr int   IRON_HIGHWAY_FORBID_COST   = 100000;  // 禁止方向A*代价
constexpr int   IRON_HIGHWAY_EXIT_COST     = 300;     // 出口区域禁止方向代价(比主高速小,方便进出)
constexpr float IRON_HIGHWAY_PIBT_BOOST    = 1000.0f; // highway上agent移动优先级提升(0=关)
constexpr int   IRON_HIGHWAY_STALL_BOOST   = 100;     // 卡住每tick额外优先级(0=关)
constexpr int   IRON_HIGHWAY_STALL_MAX     = 5000;    // stall叠加上限
constexpr int   IRON_HIGHWAY_SOUTH_PENALTY = 15;      // 南口(1019)西行额外代价(平衡出口流量,0=关)
constexpr int   IRON_HIGHWAY_PIBT_PENALTY  = 0;       // PIBT禁止方向策略: 0=跳过(硬拦), >0=加入但代价加成
constexpr int   IRON_HIGHWAY_DEBUG         = 0;       // 0=静默, 1=打印
constexpr int   IRON_HIGHWAY_CLEAR_DECISION= 1;       // 每tick清空decision_残留(防2000tick卡死,0=关)
constexpr int   IRON_HIGHWAY_FORCE_MOVE    = 1;       // 单方向highway cell强制移动(0=关,1=forward真空时跳过occupied)
constexpr int   IRON_HIGHWAY_GUIDE_PENALTY = 100000;  // 入口引导惩罚(0=关): 93个guide cell错误方向代价
constexpr int   IRON_CORE_TASK_FILTER      = 1;       // 禁止分配任务到core非highway格(0=关,1=开启)
constexpr int   IRON_HIGHWAY_FREEZE_ASSIGN = 1;       // 禁止highway上的agent分配新任务(0=关,1=在highway上不分配)
constexpr int   IRON_HIGHWAY_SKIP_TASK     = 1;       // 过滤highway+guide上的任务(0=关,1=开启)
constexpr bool  IRON_OPEN_GRID_ENABLED     = false;   // Iron左部开放区奇偶行列单向网格
constexpr bool  IRON_OPEN_GRID_HARD_ENABLED = false;  // true时直接从guide/PIBT候选图删除逆向边
constexpr bool  IRON_OPEN_GRID_ROWS_ENABLED = true;
constexpr bool  IRON_OPEN_GRID_COLS_ENABLED = true;
constexpr bool  IRON_OPEN_GRID_EXCLUSIVE_AXIS = true; // 棋盘分配行/列约束，避免每格同时禁两向
constexpr int   IRON_OPEN_GRID_AXIS_PHASE = 0;
constexpr int   IRON_OPEN_GRID_BOUNDARY_COL = 1600;   // 仅约束此列左侧
constexpr int   IRON_OPEN_GRID_CLEARANCE   = 2;       // 障碍/边界附近放松半径
constexpr int   IRON_OPEN_GRID_FORBID_COST = 100000;  // guide/A*逆向代价
constexpr int   IRON_OPEN_GRID_PIBT_PENALTY = 8;      // 执行层逆向保留，允许局部脱困
constexpr bool  IRON_OPEN_GRID_HEURISTIC_HARD_DIRECTION = true;
// Compile-time gate for direction-aware dist2path reverse expansion.
// Keep false for the default soft/no-grid builds so the compiler removes all
// per-edge highway/open-grid mask checks.  Hard-direction experiments must
// set this to true and rebuild.
constexpr bool  IRON_DIST2PATH_HARD_DIRECTION_ENABLED = false;
constexpr bool  IRON_HIGHWAY_QUOTA_ENABLED = false;   // schedule限流: 限制穿过highway连接区域/在highway上的任务
constexpr int   IRON_HIGHWAY_QUOTA_LIMIT   = 64;      // 同时活跃的highway限流任务上限

// IDEA/IRON lane traffic-light planner branch. Default matches IDEA/IRON Config.h.
constexpr int   IRON_LANE_ENABLED      = 0;       // 0=关闭, 1=开启红绿灯
constexpr int   IRON_LANE_GUARD_DIST   = 20;      // 统计agent的曼哈顿距离阈值
constexpr int   IRON_LANE_CORE_FLIP_TH = 10;      // core人数>此值冻锁不翻
constexpr float IRON_LANE_IDLE_BONUS   = 0.5f;    // 保留原参数
constexpr int   IRON_LANE_FLOW_RATIO_FLIP = 2;    // 原 IDEA/IRON 写作 2.5，int 实际按 2 使用
constexpr int   IRON_LANE_VOTE_PERIOD  = 80;      // 每N tick重新投票
constexpr int   IRON_LANE_DEBUG        = 0;       // 0=关闭所有红绿灯打印, 1=打开debug打印
constexpr int   IRON_LANE_LRU_SORT     = 1;       // 0=顺序循环算guide path, 1=LRU排序
constexpr int   IRON_LANE_OUTSIDE_VOTE = 1;       // 0=全员投票, 1=只有lane外agent投票
constexpr int   IRON_LANE_EXIT_BUFFER_RADIUS = 3; // lane出口缓冲区半径
constexpr float IRON_LANE_EXIT_PRIORITY = 1000.0f;
constexpr float IRON_LANE_BUFFER_PENALTY = 1000.0f;

// ═══════════════════════════════════════════════════════════════════
// Iron future flow（64×64 zone 级别流量预测）
// ═══════════════════════════════════════════════════════════════════
constexpr float IRON_FUTURE_FLOW_W        = 1.0f;   // 加流权重(所有段等权)
constexpr float IRON_FUTURE_FLOW_K        = 1.0f;   // 流量基数乘子
constexpr float IRON_FUTURE_FLOW_DECAY    = 0.01f;  // 1/(1+d*decay)
constexpr int   IRON_FUTURE_FLOW_ZONE_ROWS = 64;    // ff内部zone网格行数
constexpr int   IRON_FUTURE_FLOW_ZONE_COLS = 64;    // ff内部zone网格列数
constexpr float IRON_FUTURE_FLOW_LOCK_TH  = 50.0f;  // 方向锁阈值(0=关闭逆流锁)
constexpr float IRON_FUTURE_FLOW_CONGEST_CAP = 300.0f; // 拥塞上限: zone总流>=此值则拦
constexpr bool  IRON_FUTURE_FLOW_RANDOM_SHORTEST = true; // 多条zone最短路中可复现随机选路

// ═══════════════════════════════════════════════════════════════════
// HardWarehouse 专属（SCHEDULE_MODE=13 / PLANNER_MODE=13）
// 从 IDEA/warehouse_new 迁移；HARD 前缀避免复用 Iron/旧 Warehouse 参数。
// ═══════════════════════════════════════════════════════════════════
constexpr int   HARD_ZONE_ROWS       = 19;
constexpr int   HARD_ZONE_COLS       = 18;
constexpr int   HARD_MAX_RADIUS      = 1;
constexpr float HARD_DIST_WEIGHT     = 1.8f;
constexpr float HARD_TASK_LEN_WEIGHT = 1.25f;
constexpr int   HARD_LONG_TASK_TH    = 1250;
constexpr int   HARD_STATS_INTERVAL  = 10;

constexpr bool  HARD_WARE_DIRECT = false;
constexpr bool  HARD_DUMMY_GOAL_HOME = false;
constexpr bool  HARD_FULLFILL_HIGHWAY_FORCE_MOVE = false;
constexpr bool  HARD_HEURISTIC_HARD_DIRECTION = false; // mode13矩阵BFS是否复用planner轨道硬约束

constexpr float HARD_FUTURE_FLOW_W        = 1.0f;
constexpr float HARD_FUTURE_FLOW_K        = 1.0f;
constexpr float HARD_FUTURE_FLOW_DECAY    = 0.01f;
constexpr float HARD_FUTURE_FLOW_LOCK_TH  = 50.0f;
constexpr float HARD_FUTURE_FLOW_CONGEST_CAP = 300.0f;
constexpr int   HARD_FUTURE_FLOW_ZONE_ROWS = 64;
constexpr int   HARD_FUTURE_FLOW_ZONE_COLS = 64;

constexpr bool  HARD_FF_ZONE_TUNING_ENABLED     = false;
constexpr int   HARD_FF_EDGE_COLS               = 1;
constexpr int   HARD_FF_TOPBOT_ROWS             = 1;
constexpr float HARD_FF_LEFT_EDGE_CONGEST_CAP   = 80.0f;
constexpr float HARD_FF_RIGHT_EDGE_CONGEST_CAP  = 150.0f;
constexpr float HARD_FF_TOP_CONGEST_CAP         = 150.0f;
constexpr float HARD_FF_BOTTOM_CONGEST_CAP      = 150.0f;
constexpr float HARD_FF_LEFT_CORNER_PENALTY     = 30.0f;
constexpr float HARD_FF_RIGHT_CORNER_PENALTY    = 150.0f;
constexpr float HARD_FF_OUTER_PENALTY           = 50.0f;
constexpr float HARD_FF_LEFT_EDGE_PENALTY       = 0.0f;
constexpr float HARD_FF_IDLE_W_DIST             = 0.5f;
constexpr float HARD_FF_IDLE_W_REPEL            = 5.0f;
constexpr float HARD_FF_FLOW_BLOCK_PCT          = 1.0f;
constexpr float HARD_FF_FLOW_LOCK_PCT           = 1.0f;

// ═══════════════════════════════════════════════════════════════════
// Warehouse 专属
// ═══════════════════════════════════════════════════════════════════
constexpr bool  WARE_IDLE_SPAWN_GOAL = false; // warehouse无任务agent目标设为出生点，默认由MapTuner开启
constexpr bool  WARE_HEURISTIC_HARD_DIRECTION = false; // warehouse矩阵BFS是否按通道方向删逆向边
constexpr bool  WARE_IDLE_LOW_LOAD_PARKING = false; // 默认关闭：保持baseline idle逻辑
constexpr int   WARE_IDLE_PARK_WINDOW_TICKS = 1000; // 低负载停车参考的最近tick窗口
constexpr int   WARE_IDLE_PARK_SAMPLE_COUNT = 128;  // 每个idle agent随机采样候选停车点数
constexpr int   WARE_IDLE_PARK_BORDER_MARGIN = 6;   // 不把边界外圈作为停车候选
constexpr int   WARE_IDLE_PARK_RETARGET_TICKS = 200; // 随机重采样扰动周期；到达目标后会立即换点

// ═══════════════════════════════════════════════════════════════════
// MazeOptScheduler 专属（SCHEDULE_MODE=9）
// DHFULL assignment before switch_tick, then min-cost-flow partial assignment.
// ═══════════════════════════════════════════════════════════════════
constexpr int   OPT_MAZE_SWITCH_TICK = 3000;
constexpr float OPT_MAZE_ASSIGN_RATIO = 0.80f;
constexpr int   OPT_MAZE_SNATCH_MIN_PICKUP_DISTANCE = 10;
constexpr int   OPT_MAZE_CELL_SIZE = 2;
constexpr float OPT_MAZE_DIST_FIRST_W = 6.0f;
constexpr float OPT_MAZE_LATE_DIST_FIRST_W = OPT_MAZE_DIST_FIRST_W;
constexpr float OPT_MAZE_DIST_OVERALL = 0.9f;
constexpr float OPT_MAZE_DENSITY_START = -0.1f;
constexpr float OPT_MAZE_DENSITY_END = 0.2f;

// ═══════════════════════════════════════════════════════════════════
// Room 部分分配（SCHEDULE_MODE=5 的 Room 分支）
// ═══════════════════════════════════════════════════════════════════
// ASSIGN_AGENT_MODE:
//   0 = 关闭（全部分配）
//   1 = 动态筛选：按到最近K个task距离总和排序，取前ratio比例agent
//   2 = 静态随机：初始化时随机选ratio比例agent永久参与，其余永久待命
constexpr int   ROOM_ASSIGN_AGENT_MODE = 0;
constexpr float ROOM_ASSIGN_RATIO      = 1.0f;   // 0.0~1.0, 1.0=全部分配
constexpr int   ROOM_TOPK_TASKS        = 10;     // mode=1 每个agent采样最近K个task

// ═══════════════════════════════════════════════════════════════════
// OptRoom 专属（SCHEDULE_MODE=7）— 核心参数
// ═══════════════════════════════════════════════════════════════════
// ---- 核心打分 ----
constexpr float OPT_ROOM_DIST_FIRST_W    = 2.0f;   // first_weight (MapTuner验证最优)
constexpr float OPT_ROOM_DIST_OVERALL    = 0.9f;   // 路径总 cost 的全局系数
constexpr float OPT_ROOM_SHORT_TASK_W    = 1.0f;   // 短任务偏好权重
constexpr int   OPT_ROOM_TOTAL_TICKS     = 3000;   // 总仿真步数
constexpr int   OPT_ROOM_RECLAIM_MARGIN  = 1;      // reclaim 安全余量

// ---- 限流与匹配 ----
constexpr float OPT_ROOM_ASSIGN_RATIO    = 0.80f;  // IDEA/room-0628 top80 stable-snatch
constexpr int   OPT_ROOM_MATCH_MODE      = 3;      // 3=min-cost-flow top80 stable-snatch
constexpr int   OPT_ROOM_SNATCH_MIN_PICKUP_DISTANCE = 10;    // IDEA/room-0628 stable-snatch threshold
constexpr float OPT_ROOM_SNATCH_MIN_ABS_IMPROVE     = 6.0f;  // minimum absolute cost improvement
constexpr float OPT_ROOM_SNATCH_MIN_REL_IMPROVE     = 0.10f; // minimum relative cost improvement

// ---- Legacy matching modes safety filter ----
constexpr float OPT_ROOM_TIME_SAFETY     = 1.2f;   // match_mode 0/1/2 only; mode3 follows IDEA cost

// ---- 重分配 ----
constexpr int   OPT_ROOM_REASSIGN        = 0;      // 0=关闭, 1=启用重分配
constexpr int   OPT_ROOM_REASSIGN_MIN_DIST = 5;    // 重分配距离保护

// ---- Planner idle 行为 ----
// 0=legacy: 无任务agent使用dummy/spawn目标并保持普通优先级
// 1=current_low_priority: 无任务agent以当前点为目标，并设置极低优先级
constexpr int   OPT_ROOM_IDLE_MODE = 1;

// ═══════════════════════════════════════════════════════════════════
// RoomPlanner / RoomExecutor 优化参数
// 默认值全部为"关闭"状态，需通过MapTuner或环境变量显式开启
// 关闭时: RoomExecutor(5)≡DHExecutor(3), RoomPlanner(6)≡OptPlanner(1)
// ═══════════════════════════════════════════════════════════════════
// ---- Planner: flow_scale覆盖(仅room) ----
constexpr int   OPT_ROOM_FLOW_SCALE = 0;           // 0=关闭(使用全局FLOW_DECAY_SCALE)
// ---- Planner: 后期强制replan ----
constexpr int   OPT_ROOM_LATE_FORCE_REPLAN = 0;    // 0=关闭(不强制replan)
constexpr int   OPT_ROOM_REPLAN_START_TICK = 2000;  // replan生效起始tick(默认2000=后期)

// ═══════════════════════════════════════════════════════════════════
// RoomTidalPlanner (Mode 7) 可调参数
// ═══════════════════════════════════════════════════════════════════
constexpr int   OPT_TIDAL_PERIOD = 80;              // 潮汐投票周期(tick)
constexpr int   OPT_TIDAL_GUIDE_BONUS = 30;         // 跟随引导路径下一步奖励
constexpr int   OPT_TIDAL_BACKTRACK_PENALTY = 45;   // 回退惩罚
constexpr int   OPT_TIDAL_BACKTRACK_STEP = 8;       // 回退每步额外惩罚
constexpr int   OPT_TIDAL_WAIT_PENALTY = 8;         // 原地等待惩罚
constexpr int   OPT_TIDAL_FORWARD_SKIP = 4;         // 跳步前进惩罚
constexpr int   OPT_TIDAL_OFF_PATH = 45;            // 偏离路径惩罚

// ═══════════════════════════════════════════════════════════════════
// FlowDecay 专属（PLANNER_MODE=1）
// ═══════════════════════════════════════════════════════════════════
constexpr float FLOW_DECAY       = 0.9f;      // 边流量衰减系数
constexpr float FLOW_DECAY_OPPOSITE = 0.99f;  // IDEA/IRON 逆流衰减系数
constexpr int   FLOW_DECAY_SCALE = 100;        // 放大因子
constexpr bool  OPT_FLOW_CONTINUE_NEXT_ERRAND = false; // FlowDecay: plan内到达当前errand后临时追下一个errand
constexpr float OPT_FLOW_GUIDE_COST_TO_PATH_WEIGHT = 1.0f; // PIBT: guide距离中cost_to_path的权重
constexpr bool  OPT_PIBT_FORWARD_BREAK_TIE = true;
constexpr int   GUIDE_FLOW_OPPOSITE_W = 1;
constexpr int   GUIDE_FLOW_SAME_W = 1;        // IDEA/IRON Config.h 写作 int 1.3，实际等价为 1
constexpr bool  WARE_DIRECT      = false;      // Warehouse 通道定向策略开关
constexpr int   OPT_FLOW_TURN_PENALTY = 0;      // Flow guide path中每次转弯额外cost
constexpr int   OPT_FLOW_START_TURN_PENALTY = 2; // Flow guide第一步相对当前朝向的转弯cost
constexpr float OPT_FLOW_TURN_TIE = 0.1f;       // Flow guide path同分时的转弯tie-break
constexpr int   OPT_FLOW_VERTEX_COST_MODE = 4;  // 0=原版base,1=二次,2=指数,3=线性+指数,4=线性+二次尾部
constexpr int   OPT_FLOW_VERTEX_COST_THRESHOLD = 0;
constexpr int   OPT_FLOW_VERTEX_COST_WEIGHT = 45;
constexpr int   OPT_FLOW_VERTEX_COST_CAP = 100000;
constexpr float OPT_FLOW_VERTEX_COST_EXP_BASE = 3.0f;
constexpr int   OPT_FLOW_VERTEX_COST_LINEAR_END = 4;
constexpr float OPT_FLOW_VERTEX_SENS_DECAY = 0.92f;
constexpr int   OPT_FLOW_VERTEX_BASE_WEIGHT = 80;
constexpr bool  OPT_FLOW_VERTEX_DIRECTIONAL = false; // guide: weight vertex flow by direction relative to candidate move
constexpr int   OPT_FLOW_VERTEX_SAME_DIR_PCT = 100;
constexpr int   OPT_FLOW_VERTEX_CROSS_DIR_PCT = 100;
constexpr int   OPT_FLOW_VERTEX_OPPOSITE_DIR_PCT = 100;
constexpr bool  OPT_FLOW_VERTEX_CAPACITY_NORM = false; // guide: scale vertex flow by local degree capacity
constexpr int   OPT_FLOW_AWAY_PENALTY = 0; // guide: cost for a step that increases BFS distance to goal
constexpr bool  OPT_RANDOM_LANE_HARD_ENABLED = false;
constexpr int   OPT_RANDOM_LANE_SOFT_PENALTY = 0; // guide-path cost for moving against an alternating lane
constexpr float OPT_RANDOM_LANE_SOFT_TIE = 0.0f; // equal-cost guide tie-break only; never lengthens a path
constexpr int   OPT_RANDOM_LANE_AXIS_MODE = 0; // 0=both, 1=horizontal only, 2=vertical only
constexpr bool  OPT_RANDOM_LANE_ROW_EVEN_EAST = true;
constexpr bool  OPT_RANDOM_LANE_COL_EVEN_NORTH = true;
constexpr bool  OPT_P1_FLOW_VERTEX_PENALTY_ENABLED = true; // P1: one switch for all added vertex-flow penalties
constexpr bool  OPT_FLOW_DYNAMIC_TIME_ENABLED = false; // FlowDecay: adapt PIBT reserve from previous actual time
constexpr int   OPT_FLOW_DYNAMIC_TIME_MARGIN_MS = 50;
constexpr int   OPT_FLOW_PIBT_RESERVE_MS = 200; // FlowDecayPibtReserve: minimum time kept for PIBT
constexpr int   OPT_FLOW_PIBT_RESERVE_MIN_MS = 180; // FlowDecay adaptive reserve lower bound
constexpr int   OPT_FLOW_PIBT_RESERVE_MAX_MS = 320; // FlowDecay adaptive reserve upper bound
constexpr int   OPT_FLOW_PIBT_RESERVE_MARGIN_MS = 50; // Extra slack above measured PIBT time
constexpr int   OPT_FLOW_PIBT_RESERVE_STEP_UP_MS = 60; // Fast increase when PIBT cannot finish all steps
constexpr int   OPT_EPIBT_FLOW_VERTEX_MODE = 4;
constexpr float OPT_EPIBT_TURN_MULT = 1.0f;
constexpr int   OPT_EPIBT_FLOW_VERTEX_THRESHOLD = 4;
constexpr float OPT_EPIBT_FLOW_VERTEX_WEIGHT = 1.0f;
constexpr int   OPT_EPIBT_FLOW_VERTEX_CAP = 1000;
constexpr float OPT_EPIBT_FLOW_VERTEX_EXP_BASE = 0.5f;
constexpr int   OPT_EPIBT_FLOW_VERTEX_LINEAR_END = 4;
constexpr int   OPT_EPIBT_FLOW_VERTEX_BASE_WEIGHT = 0;
constexpr bool  OPT_EPIBT_PARALLEL_GUIDE = false; // P10: parallel guide-path search

constexpr bool  OPT_DIST2PATH_PREWARM_ENABLED = false; // FlowDecay parallel guide-path distance cache prewarm
constexpr int   OPT_DIST2PATH_PREWARM_RADIUS = 3;   // FlowDecay PIBT guide-path distance cache prewarm radius
constexpr int   OPT_DIST2PATH_PREWARM_THREADS = 0;  // 0=hardware_concurrency-1
constexpr int   OPT_DIST2PATH_PREWARM_MIN_LEFT_MS = 50; // stop enqueueing near flow deadline

// PIBT cell-level historical occupancy penalty (currently wired for TestUsefulFlowDecay).
constexpr bool  OPT_PIBT_HISTORY_CONGESTION_ENABLED = false;
constexpr int   OPT_PIBT_HISTORY_WINDOW = 500;
constexpr float OPT_PIBT_HISTORY_FREE_THRESHOLD = 0.10f;
constexpr float OPT_PIBT_HISTORY_QUAD_THRESHOLD = 0.35f;
constexpr float OPT_PIBT_HISTORY_LINEAR_WEIGHT = 0.5f;
constexpr float OPT_PIBT_HISTORY_QUAD_WEIGHT = 2.0f;
constexpr float OPT_PIBT_HISTORY_CAP = 3.0f;
constexpr float OPT_PIBT_HISTORY_QUAD_POWER = 2.0f;
constexpr int   OPT_PIBT_HISTORY_SORT_MODE = 0; // 0=additive,1=tie-break,2=additive within best-base band
constexpr float OPT_PIBT_HISTORY_TIE_BASE_EPS = 0.0f;
constexpr bool  OPT_PIBT_HISTORY_APPLY_TO_WAIT = true;
constexpr int   OPT_PIBT_HISTORY_GOAL_EXEMPT_DIST = -1; // <0 disables; skip penalty when base h <= value
constexpr bool  OPT_PIBT_HISTORY_STATS_ENABLED = true;
constexpr int   OPT_PIBT_HISTORY_STATS_INTERVAL = 500;

// ═══════════════════════════════════════════════════════════════════
// 距离矩阵预计算（共用）
// ═══════════════════════════════════════════════════════════════════
constexpr bool  PRECOMPUTE_HEURISTIC = true;
constexpr int   MAX_PRECOMPUTE_CELLS = 100000000;
constexpr bool  TURN_AWARE_HEURISTIC = false;

// ═══════════════════════════════════════════════════════════════════
// Executor（Origin 逻辑在 src/Executor.cpp 中）
// ═══════════════════════════════════════════════════════════════════
constexpr int   ORIGIN_APPEND_STEPS = 0;       // 0=自动, >0=固定步数
constexpr bool  CONGESTION_ADAPTIVE_APPEND = false;

// ═══════════════════════════════════════════════════════════════════
// DH-derived executors (mode3 DHExecutor, mode5 RoomExecutor)
// ═══════════════════════════════════════════════════════════════════
constexpr bool  DH_EXECUTOR_CEIL_WINDOW = true; // ceil(comm/action_duration)+1 instead of floor+1
constexpr int   DH_EXECUTOR_WINDOW_SIZE_EXTRA = 0; // MapTuner enables extra staged timesteps per map
constexpr bool  DH_EXECUTOR_EMPTY_CELL_FIFO = false; // oldest adjacent FW request wins an empty target cell
constexpr int   DH_EXECUTOR_EMPTY_CELL_FIFO_MIN_WAIT = 30;
constexpr bool  DH_EXECUTOR_EMPTY_CELL_FIFO_STALE_FRONT_ONLY = false;
constexpr int   DH_EXECUTOR_TEMP_PASS_MIN_ACTIONS_AWAY = 3;
constexpr int   DH_EXECUTOR_TEMP_PASS_MAX_BLOCKERS = 0; // 0=unlimited; positive caps queue entries crossed

} // namespace optsvr
