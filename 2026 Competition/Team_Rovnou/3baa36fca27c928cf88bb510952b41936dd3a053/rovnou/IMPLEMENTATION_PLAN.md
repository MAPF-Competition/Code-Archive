# rovnou 実装計画（IMPLEMENTATION_PLAN）

rovnou は LORR26 プランナーの from-scratch 再実装であり、`rovnou/` 配下に既存コード・既存テストから完全隔離して構築する。中心テーゼは **supply-first の混雑平衡管理** — スループットは K*（実効稼働台数）× rate（1台あたり完了率）の平衡点で決まり、その平衡点を支配する binding constraint は **guide-path 供給**である（orz 実測: K 1200→1800 で processed/required 55%→8% に崩壊し K 単独引き上げは NULL）。この実測法則群の上に、タイムスケール層別アーキテクチャ（static / slow / mid / fast / exec）として再構成する。全機能は env-gate **default-OFF** で出荷され、per-map ゲート（§5）を通過したマップのみ pin を flip する。ゲート未通過の間、incumbent（dp_fork 経路）は byte-identical に保たれ、提出スコアは incumbent を絶対に下回らない。

---

## §0 エグゼクティブサマリ

### 0.1 設計コミットメント（5 箇条）

1. **Supply-first**: throughput = K* × rate の混雑平衡。K* は読み値であり、supply（guide-path 生成スループット、`supply_processed/supply_required`）が機構。K を触る変更は必ず supply_ratio を併記し、供給が追認しない限り K を上げない（§1.0、§5 M2/M3）。
2. **タイムスケール層別、racing はしない**: within-tick の候補レース・選択は死に筋（T4: corr<0.40、regret 0.27%）。並列化は候補間ではなくタイムスケール間（{static, slow, mid, fast, exec}）とデータ並列（agent 単位の guide-A* バースト）で行う（§1.1、§4）。
3. **測定が機能に先行**: 最初の成果物は planner ではなくテレメトリ + ハーネス（M0）。counters + [Knobs] バナー + verify_knobs 登録 + kill criterion のないモジュールは merge しない。判定は frozen-binary paired A/B + ログで行い、スコア単独の差は証拠としない（§2、§5.0）。
4. **fork-join within-call の決定論**: call をまたいで生存するワーカースレッド・background solve は全面禁止（LORR_ASYNC 939→0 の墓標）。並列実行はすべて planner call 内（または 30 分 preprocess 内）の fork-join で、T=1 ↔ T=24 が byte-identical。deadline は work-unit 第一義、壁時計は cut を記録する安全網のみ（§1.6、§4.1–4.2）。
5. **thin executor + CONDITIONAL window 層**: exec は毎 tick の GO/STOP 裁定 + delay 推定のみ（STOP の 99.5% は planner 計画済み W — executor 軸の直接スループット EV ~0 の実測）。fast 層（反復 causalPIBT）は planner call 内（min_comm cadence）でのみ走り、毎 tick には走らない。time-window 予約層は CONDITIONAL/deferred であり、着手可否を定義する正規トリガは **§5.1 M6 の entry 行ただ一箇所**（§1.1、§3.4、§4.1）。

### 0.2 rovnou が再建**しない**もの

- **per-agent cleverness 軸**: selection objective の改良（K-saturation 単体証明: block≈distance≈two-window 収束、objective 非依存の flow-ceiling）、errand look-through（mechanism PASS / e2e NULL）、executor rebuild（ceiling neutral）、BTPG（frozen-arm fires=0 inert）、within-run SA（4 系統 null）— いずれも実測で閉じた軸。
- **racing / within-tick 候補選抜**: 候補プールは realized-homogeneous（corr<0.40）。ベストオブ N・並列 refine は設計に含めない。
- **スケジューラ単独軸**: fulfill 実測で axis closed。demand shaping（M5）は場の容量推定（M4）と pipeline KPI を伴う形でのみ再訪する。

### 0.3 incumbent（dp_fork lane）との関係

- incumbent lane は止めない。P1（dynamic priority cap）/ P2（work-counter push bound）等の NMS port は incumbent 側で出荷・計測を継続する（並列ゲート名の PAR- 接頭辞はこの P1/P2 との ID 衝突を避けるため）。
- rovnou は incumbent と**同居**して default-OFF のまま提出物に入る（M0 の OFF バイト同一証明が担保）。あるマップの該当ゲートが全て pass したときのみ、そのマップの pin を flip する（per-map flip、global default 禁止）。
- incumbent 側で得た pin・法則は §5.3.2 の移送表に追記され、rovnou のゲート設計へ反映される。両レーンの成果はどちらが勝っても per-map pin として合流する。提出スコアの単調性（incumbent を下回らない）が両レーン共通の不変量。

---

## §1 コアアーキテクチャとディレクトリ構造

### 1.0 設計テーゼ（recap）

rovnou は「混雑平衡の管理装置」である。スループットは K*（実効稼働台数）× rate（1台あたり完了率）の平衡点で決まり、その平衡点を支配するのは **guide-path 供給**（orz 実測: K 1200→1800 で processed/required 55%→8% に崩壊し NULL）である。よって supply-first: 供給が追認しない限り K を上げない。制御は**タイムスケールで層別**する — static（30分前処理）/ slow（~100–500 tick、場と容量）/ mid（planner call 毎 = min_comm cadence、供給と K* 制御）/ fast（call 内・反復、1-step 実行核）/ exec（毎 tick、GO/STOP のみ）。within-tick の候補レース・選択は死んでいる（corr<0.40）ので、並列化は候補間ではなくタイムスケール間で行う。全モジュールは env-gate default-OFF（`LORR_ROVNOU`）で、incumbent（dp_fork 経路）はゲート通過まで byte-identical を維持する。

### 1.1 タイムスケール層の全体像

| 層 | 周期 | 責務 | 書き込み対象（single-writer） |
|---|---|---|---|
| `static` | episode 前 30 分×1回 | tiered oracle / RegionGraph / open-map fallback 構築 | 前処理成果物のみ（以後 read-only） |
| `slow` | ~100–500 tick（既定 ~100）。実行は planner call 末尾の固定 % slice | Φ場更新・実測 regional capacity・compass | `FieldPhi`（back buffer、epoch 境界 swap）, `RegionGraph.realized_capacity` |
| `mid` | planner call 毎（min_comm 250–5000ms = 2.5–50 tick 相当、instance 依存） | 需要整形・flow 分解による guide 供給・K* 制御・commit pipeline | `GuidePathPool`, `SupplyLedger`, `FleetState.admit_state` |
| `fast` | planner call 内・反復（**毎 tick には走らない**） | iterative causalPIBT・push bound・staged queue 組み立て | `GuidePath.cursor`, staged actions |
| `exec` | 毎 tick（毎 tick 呼ばれるのはこの層**のみ**） | delay 推定・GO/STOP 裁定（thin） | `FleetState.delay_ticks_left`, GO/STOP 出力 |

exec の time-window reservation 層は **CONDITIONAL/deferred**: executor 軸はスループット上振れ ~0 と実測済み（[BTPGSCAN] STOP の 99.5% は planner 計画済み W）。唯一の候補地は rand（STOP 10x 増幅, go_rate 75%）。**着手可否の条件を定義するのは §5.1 M6 の entry 行ただ一箇所**であり、本計画の他の箇所（§3.4 を含む）はすべてそこへの参照である。`exec/window_reserve.h` はインターフェーススタブのみ切り、実装は M6 entry 成立まで後置。

### 1.2 ディレクトリツリー（全文）

```
rovnou/
├── CMakeLists.txt                  # standalone subproject (project(rovnou))。単体ビルド可
├── IMPLEMENTATION_PLAN.md          # 本ドキュメント
├── core/                           # 依存ゼロの型と規約（stdlib-only 純粋ヘッダ、憲法第9条）。全層がここだけに依存してよい
│   ├── types.h                     # Tick/AgentId/Cell/Orientation/ActionKind の強い型 + kInvalid 定数 + ActionState（§3.1.1）
│   ├── episode_config.h            # frozen EpisodeConfig。getenv/map_config 解決は resolve() の一箇所のみ（全節の正本）
│   ├── fleet_state.h               # FleetState SoA（§1.4）。ホットループが舐める唯一の配列群
│   ├── predict.h                   # PredictedState 予測器（§3.1.3）。allocation-free の純関数 — staged queue 走査のみ、可変状態 writer なし
│   ├── rng.h                       # splitmix64 派生の per-agent / per-cell tie-breaker（rand() 全面禁止）
│   ├── deadline.h                  # work-unit 予算主・壁時計は安全網の Deadline 型（決定論 §1.6 / soft-budget §3.5）
│   ├── grid.h                      # 独自 Grid ビュー（framework Grid の read-only スナップショット; inc/ 非依存）
│   └── span_util.h                 # 固定長 slab / CSR 用の小道具
├── static/                         # 30 分 offline preprocess（map 公開・task なし）
│   ├── map_signature.h             # マップのハッシュ署名 → per-map pin dispatch（map_config.h 方式踏襲）
│   ├── tiered_oracle.h             # 距離オラクル front: tier を map ごとに選択（下記 3 実装を隠蔽）
│   ├── allpairs_builder.cpp        # int16 三角 all-pairs（orz 9.3GB, eval box 30 分で構築。LFS 出荷しない）
│   ├── landmark_oracle.h/.cpp      # iron 級 (3.4M cells) 用 landmark/差分ヒューリスティック tier
│   ├── ondemand_oracle.h           # 小マップ用 BFS-on-demand + キャッシュ tier
│   ├── region_graph_builder.cpp    # corridor/room 系: door・回廊検出 → RegionGraph（CSR）
│   ├── open_map_partition.cpp      # open-map fallback: 幾何分割（グリッドタイル）+ 実測容量列の初期化
│   │                               #   ※ corridor 抽象は orz/bos/rand で縮退する（実測）。EV の在処は open 側
│   └── preprocess_main.cpp         # 前処理エントリ（成果物を artifacts/ にシリアライズ + 版数スタンプ）
├── slow/                           # 場・容量・compass。mid::plan 末尾の固定 % slice で走る（常駐スレッドなし、§4.3）
│   ├── field_phi.h                 # FieldPhi: セル毎方向コストバイアス場。double-buffer + generation（epoch 境界 swap、§4.3）
│   ├── capacity_estimator.h        # region 実効容量: realized completions からの EWMA 推定（幾何値を上書き）
│   │                               #   delay 希薄化補正 c_eff の検証ゲート/kill は §3.2.3(c)（計器 = capacity_error）
│   ├── compass.h                   # completions-only compass（within-run corr 0.91-0.97 検証済み）
│   │                               #   between-K 判別は未検証 → 較正ゲートの正本は §5.2（G-K）
│   └── slow_loop.h                 # 上 3 つの起動順序と予算配分（slow 全体で call 予算の固定 %）
├── mid/                            # 供給と制御。rovnou の心臓
│   ├── demand_shaper.h             # errand chain 全体（task_pool 起点）を見た目的地需要の整形
│   ├── guide_supply.h              # flow 分解による guide-path 供給。FW の「艦隊規模 trajectory 修理」義務の後継
│   │                               #   event-driven（逸脱トリガ）re-decomposition。gate: 修理スループット ≥ incumbent FW(400/cycle)（§5 M2-R）
│   ├── guide_path_pool.h           # GuidePathPool: 固定 slab + generation counter（§1.4）
│   ├── kstar_controller.h          # supply-coupled K* 制御: admit は supply_processed/supply_required でゲート、admit-slow/evict-fast
│   │                               #   evict 先 = 低トラフィックセルへの parked-depot-drift（room congealing: 停止ロボ=壁）
│   ├── supply_ledger.h             # SupplyLedger（§1.4）: required/processed/admitted/evicted の単一台帳
│   └── commit_pipeline.h           # CommitPipeline（§1.4）: cadence・staged depth・admission を測定可能な契約にする
│                                   #   （errand look-through tombstone: agent-time を空けても pipeline が吸収する）
├── fast/                           # 実行核。1 planning call 内で完結、状態は pool の cursor 以外持たない
│   ├── causal_pibt.h               # iterative causalPIBT（明示スタック。再帰は fleet3600 で worker stack 破壊の実測）
│   │                               #   depth 上限 + parking accounting（打ち切った agent は PARKED 計上、黙殺しない）
│   ├── push_bound.h                # work-counter push 上限（pin 1000-3000）+ planned-agent への push skip（NMS 移植）
│   ├── guide_follow.h              # guide-path 追従コスト（Φ場バイアス込み）。1-step 再決定 = 毎 call 全 agent
│   └── commit_assembler.h          # staged action queue 組み立て（深さ ≤ CommitPipeline.staged_depth_max）
├── exec/                           # thin。毎 tick 呼ばれるのはこの層だけ
│   ├── delay_estimator.h           # tick+1 で顕在化する delay の per-agent 残り推定（1-200 tick, 分布 pin）
│   ├── go_stop.h                   # GO/STOP 裁定。訪問順 priority inversion（front-only GO）を避ける安全順序外 GO
│   │                               #   STOP 原因 4 分類 = {delay, safety, order, queue_empty}（§3.3）
│   └── window_reserve.h            # ★CONDITIONAL/deferred: §5.1 M6 entry 成立まで実装後置。インターフェースのみ定義
├── telemetry/                      # 全モジュール必須の計装。module = counters + kill criterion がセット
│   ├── knobs_banner.h              # [Knobs] バナー出力 + verify_knobs 登録（最初の deliverable。測定の宗教）
│   ├── counters.h                  # 名前付き counter レジストリ（fires/supply_admitted/supply_evicted/stalls…）episode 末に 1 行 JSON
│   ├── kpi.h                       # pipeline KPI publish（正準 4 KPI）: commit_cadence_ticks / staged_depth_p50(+mean) / admission_per_tick / empty_queue_ticks
│   └── trace.h                     # agent×tick トレース（既存 microscope scripts/trace_view.py 互換フォーマット）
├── adapters/                       # framework との唯一の接点。framework 型 (SharedEnv 等) はこの層の外に漏らさない
│   ├── rovnou_entry.h/.cpp         # ★main build に含まれる唯一の TU。LORR_ROVNOU ゲート（episode 冒頭 1 回解決）
│   ├── env_snapshot.h              # SharedEnv → FleetState/Grid スナップショット変換（毎 call 差分更新）
│   ├── planner_bridge.cpp          # MAPFPlanner::plan 相当の入口 → mid::plan + fast::step
│   ├── scheduler_bridge.cpp        # TaskScheduler 相当の入口 → demand_shaper（call 順: scheduler が先）
│   └── executor_bridge.cpp         # 毎 tick 入口 → exec::arbitrate
├── tests/                          # rovnou 専用ハーネス。既存 tests/ とは独立、CTest 名前空間 rovnou.*（ドット区切り）
│   ├── CMakeLists.txt
│   ├── harness/
│   │   ├── arena.h                 # arena-grade 小型 sim（本計画で「arena」に統一。旧称 microsim/sim/microsim.h は廃止）
│   │   │                           #   multi-tick atomic action・STOP 凍結・delay 注入を忠実再現
│   │   ├── replay.h                # episode inputs（map/tasks/delay 列/work-unit cut 列）の記録と byte-identical 再生
│   │   └── fixtures/               # 8x8〜64x64 の合成マップ + 実 7 マップの切り抜き
│   ├── unit/                       # 層ごと: oracle 正当性 / pibt 押し出し / ledger 収支 / controller 非対称性
│   ├── determinism/                # 同一入力 2-run byte-identical テスト + 「ループ内 getenv/string 検出」guard テスト
│   └── golden/                     # golden replay（コミット毎に差分ゼロを CI で確認）
├── bench/
│   ├── bench.py                    # frozen-binary paired A/B + --expect 契約（§2 T-5。既存 scripts/ab_bench.sh の流儀を踏襲）
│   ├── ctr_view.py                 # [ROVNOU:CTR] 行パーサ + KPI 1 画面（supply/pipe/compass 並置）
│   └── ledger_view.py              # [ROVNOU:LEDGER] 行パーサ + ウィンドウ系列プロット
├── gpu/                            # optional lane（A10G インスタンス時のみ; CPU-only 64GB でも全機能成立が前提）
│   └── field_solve.cu              # GPU-A（§4.4）: FieldPhi の GPU 解（slow 層の代替バックエンド。機能等価・数値一致テスト付き）
└── docs/
    ├── CONSTITUTION.md             # §1.7 の憲法（PR テンプレから参照必須）
    ├── INTERFACES.md               # §1.5 契約の正本（シグネチャ変更はここを先に更新）
    └── TELEMETRY_SCHEMA.md         # イベント語彙の正本（§2 T-1。新イベント追加はここへの追記 + パーサテストが必須）
```

### 1.3 CMake 形状

```cmake
# rovnou/CMakeLists.txt — 単体でも configure/build/test できる
cmake_minimum_required(VERSION 3.16)
project(rovnou CXX)
add_library(rovnou_core   STATIC core/... )
add_library(rovnou_static STATIC static/...)   # preprocess_main は add_executable(rovnou_preprocess)
add_library(rovnou_engine STATIC slow/... mid/... fast/... exec/... telemetry/...)
target_link_libraries(rovnou_engine PUBLIC rovnou_core Threads::Threads)  # lifelong の Threads 欠落事故を繰り返さない
if(BUILD_TESTING)
  enable_testing()
  add_subdirectory(tests)          # テスト名は rovnou.unit.*, rovnou.det.*, rovnou.golden.*（`ctest -R '^rovnou\.'` で単独実行）
endif()
```

メインビルド側（ルート `CMakeLists.txt`）は 2 行だけ:

```cmake
add_subdirectory(rovnou)
target_sources(lifelong PRIVATE rovnou/adapters/rovnou_entry.cpp)  # 結合点はこの 1 TU のみ
target_link_libraries(lifelong PRIVATE rovnou_engine)
```

- `rovnou_entry.cpp` 内で `EpisodeConfig::resolve()` が `LORR_ROVNOU` を **episode 冒頭に 1 回だけ** 読む。OFF なら既存 dp_fork 経路へ即 return（byte-identical 保証）。framework 側フックとの対応は §5.3.1。
- rovnou のどのファイルも `default_planner/*` と `src/dp_fork/*` を **include しない**（eval は default_planner を pristine で上書きする実測事故があるため、シンボル依存ゼロを CI の link テストで担保）。
- 出荷時は env ではなく `static/map_signature.h` の per-map pin で ON/OFF（eval は env 変数を一切設定しない）。

### 1.4 コアデータ構造（C++ スケッチ）

```cpp
// core/episode_config.h — episode 開始時に一度だけ構築し、以後 const 参照で配布
// ★frozen config の正本はこのファイルの resolve() ただ一箇所（旧称 RovnouConfig / Config::from_env() /
//   adapters/rovnou_config.h はすべて本構造体に統一）。per-map pin 表（map_signature → pin 値）は
//   static/map_signature.h + adapters 側の表が持ち、resolve() がそれを引いて焼き込む（役割分離）。
struct EpisodeConfig {
  MapSignature map_sig;          // per-map pin のディスパッチキー
  int32_t  num_agents;           // K_total（フリート総数, 50-10000）
  uint64_t base_seed;            // 全決定論 RNG の根
  // timing（framework 観測値、以後不変）
  int      plan_budget_ms;       // planner 1 call の壁時計予算
  int      ticks_per_plan;       // planning cadence の tick 換算
  int      action_dmax;          // max_counter d (3-10)
  // per-map pins（map_config 方式; dev では env が上書き可、eval は pin のみ）
  int      kstar_init;           // K* 初期値（例: orz 1200）
  int      push_bound;           // fast 層 work-counter 上限（1000-3000）
  int      staged_depth_max;     // staged action queue 深さ上限
  float    admit_step_max;       // K* admit-slow 側: 1 call あたり admit 上限比
  float    evict_trigger;        // supply_processed/supply_required がこれを割ったら evict-fast 発動
  bool     enable_window_layer;  // CONDITIONAL 層（default false; §5.1 M6 pass 後 rand のみ flip 候補）
  bool     use_open_map_partition; // corridor 抽象 or open fallback の選択（static が決めて焼き込む）
  int      burst_threads;        // call 内 fork-join バースト幅（≤32、PAR-2 で per-map pin。§4.1）
  // dev-only（eval では常に default）
  enum class Mode : uint8_t { kNull, kShadow, kLive };
  Mode     mode;                 // LORR_ROVNOU_MODE ∈ {null(全員W), shadow(計算するが incumbent 出力), live}
  struct TraceConfig {           // LORR_ROVNOU_TRACE_{AGENTS,TICKS,OUT,MAX_MB} を resolve() で 1 回だけパース
    AgentSet    agents;          //   csv|auto|all
    TickRange   ticks;           //   start:end
    std::string out_path;        //   trace sink
    int         max_mb = 1024;   //   決定的打ち切り上限（§2 T-5）
  } trace;
  std::string record_path;       // LORR_ROVNOU_RECORD（episode 入出力 capture、§2 T-4）
  static EpisodeConfig resolve(const SharedEnvView&);  // getenv はこの実装内にのみ存在
};
```

```cpp
// core/fleet_state.h — SoA。1 配列 = 1 責務 = 1 writer（右コメントが writer）
struct FleetState {
  int32_t K;
  std::vector<int32_t>  loc;               // writer: adapters/env_snapshot（観測のみ）
  std::vector<int8_t>   ori;               // writer: env_snapshot
  std::vector<int8_t>   cur_action;        // 実行中 action（multi-tick atomic）writer: env_snapshot
  std::vector<int16_t>  action_ticks_left; // STOP 中は凍結。writer: env_snapshot
  std::vector<int32_t>  goal_cell;         // 現 errand 目的地。writer: mid/demand_shaper
  std::vector<int16_t>  errand_idx;        // chain 内位置（chain は task_pool が正; 全 chain を見る）writer: demand_shaper
  std::vector<int32_t>  guide_id;          // GuidePathPool slot（= agent id, -1 は供給待ち）writer: mid/guide_supply
  std::vector<uint32_t> guide_gen;         // 参照 generation。pool 側と不一致なら stale。writer: guide_supply
  std::vector<int8_t>   admit_state;       // ACTIVE/PARKED/EVICTING。writer: mid/kstar_controller
  std::vector<int32_t>  park_cell;         // PARKED 時の depot（低トラフィックセルへ drift）writer: kstar_controller
  std::vector<int16_t>  delay_ticks_left;  // writer: exec/delay_estimator
  std::vector<uint32_t> tie_seed;          // base_seed から splitmix64 派生。episode 中不変
};
```

```cpp
// mid/guide_path_pool.h — 再割当てなしの固定 slab + generation
struct GuidePath {
  uint32_t gen;        // 書き換えのたびに +1。読者は (guide_id, guide_gen) の一致で鮮度検証
  uint16_t len;
  uint16_t cursor;     // ★唯一の例外的越境 write: fast 層のみが単調に進める
  int32_t  cells[kMaxGuideLen];   // 固定長。ヒープ再確保をホットパスから排除
};
struct GuidePathPool {
  std::vector<GuidePath> slab;    // size == K_total; agent i の slot は slab[i]（単一所有）
  uint32_t epoch;                 // planner call 毎 +1。event-driven re-decomposition の会計単位
  // writer: mid/guide_supply のみ（cursor を除く）。exec/slow は const 参照のみ
};
```

```cpp
// static/region_graph.h — corridor 系と open 系を同一 API で
struct RegionGraph {
  int32_t R;
  std::vector<int32_t> cell2region;       // 全セル → region id
  std::vector<int32_t> adj_offsets;       // CSR 隣接
  std::vector<int32_t> adj;
  std::vector<int16_t> portal_width;      // 境界通行幅（room: 42 個の 1-wide door がここに出る）
  std::vector<float>   static_capacity;   // 幾何由来（preprocess で確定、以後 read-only）
  std::vector<float>   realized_capacity; // ★唯一の可変列。writer: slow/capacity_estimator（実測 completions 由来）
                                          //   場と同じく back buffer に書き、epoch 境界で swap（§4.3 の世代規約）
  bool is_open_partition;                 // open-map fallback（タイル分割）で作られた印
};
```

```cpp
// mid/supply_ledger.h — supply-coupled K* 制御の唯一の台帳
// telemetry への emit 名（正準）: supply_required / supply_processed / supply_admitted / supply_evicted
// （§2 T-1 の受け入れリスト・§5 M2/M3 の expect と同一名。旧 guide_required 等の別名は廃止）
struct SupplyLedger {
  // call-window counters（planner call 冒頭でリセット）
  uint32_t required;    // guide-path を要求した agent 数
  uint32_t processed;   // 供給（生成 or re-decomposition）に成功した数
  uint32_t admitted;    // 新規 ACTIVE 化
  uint32_t evicted;     // PARKED 化
  // EWMA（slow/compass の入力）
  float supply_ratio_ewma;      // processed/required — 55%→8% 崩壊を検知する主計器
  float completions_ewma;       // completions-only compass の素材
  // between-K 較正ゲート（§5.2 G-K）用の履歴 ring
  struct Snapshot { int32_t k_active; float supply_ratio; float completions; uint32_t epoch; };
  std::array<Snapshot, 64> ring; uint32_t ring_head;
  // writer: mid 層のみ。slow/telemetry は const 参照
};
```

```cpp
// mid/commit_pipeline.h — 「空けた agent-time は pipeline が吸収する」への明示契約
struct CommitPipeline {
  // 設定（EpisodeConfig pin）
  int cadence_ticks;         // commit 周期
  int staged_depth_max;      // per-agent staged queue 深さ上限
  // 実測 KPI（正準 4 KPI — 名称は全節・全ゲートで共通。telemetry/kpi.h が毎 call publish）
  // 供給系レバーはこの 4 KPI を動かさない限り NULL 判定（憲法第8条）
  float    commit_cadence_ticks;     // 実 commit 間隔（tick）
  float    staged_depth_p50;         // 実 staged 深さ p50（+ 補助に staged_depth_mean / p10）
  float    staged_depth_mean;
  float    admission_per_tick;       // 供給→commit を通過した action 数 / tick
  uint32_t empty_queue_ticks;        // pipeline-bound の直接指標（maze 10.4% の再現計器）
};
```

`core/predict.h`（PredictedState）のスケッチは §3.1.3 に置く — allocation-free の純関数であり可変状態の writer を持たないため、single-writer 表には現れない。

### 1.5 レイヤ間インターフェース契約

正本は `rovnou/docs/INTERFACES.md`。シグネチャと所有権:

```cpp
// static → 全層（preprocess 後 read-only; スレッド安全は不変性で担保）
const TieredOracle& StaticData::oracle() const;       // dist(Cell,Cell) — tier は map で確定済み
const RegionGraph&  StaticData::regions() const;      // realized_capacity 列のみ slow が書く（back buffer 経由）

// adapters（framework 呼び出しスレッド上。framework 型はここで死ぬ）
void EnvSnapshot::refresh(const SharedEnv&, FleetState& out);   // 観測列（loc/ori/action/…）の唯一の writer

// exec — 毎 tick。予算 <1ms、割当てゼロ、読むのは FleetState と staged queue のみ
GoStopMask exec::arbitrate(const EpisodeConfig&, const FleetState&,
                           const StagedQueues&, Tick now);      // 書くのは出力 mask と delay_ticks_left のみ

// mid — planner call 毎。call 予算の主消費者
PlanResult mid::plan(const EpisodeConfig&, const FleetState&, const FieldPhi&,
                     const RegionGraph&, GuidePathPool& pool,   // sole writer (cursor 除く)
                     SupplyLedger& ledger,                      // sole writer
                     CommitPipeline& pipe, Deadline d);

// fast — mid::plan の内部から反復呼び出し。副作用は cursor 前進と staged 出力のみ
StepResult fast::step(const EpisodeConfig&, const FleetState&,
                      GuidePathPool& pool /*cursor only*/,
                      PushBudget& wb, StagedQueues& out, Deadline d);

// slow — mid::plan 末尾の固定 % slice で実行（常駐スレッド禁止）。
// 書き込みは FieldPhi/realized_capacity の back buffer のみ、公開は epoch 境界の swap（§4.3）
void slow::update(const FleetState&, const SupplyLedger&,
                  RegionGraph& rg /*realized_capacity back buffer のみ*/, FieldPhi& phi /*back buffer sole writer*/);
```

**スレッド所有権の規則:**
1. すべての可変状態の書き込みは framework の呼び出しスレッド（planner call / executor call）上で起きる。**call をまたいで生存するワーカースレッドは禁止**（LORR_ASYNC 939→0 の墓標）。
2. 並列化は fork-join のみ、区間は次の **3 箇所**に限定: (a) static preprocess（warm 5.25x 実績方式）、(b) mid/guide_supply の path 生成バースト、(c) slow::field solve（call 末尾 slice 内; GPU-A 採択時は GPU バックエンド）。いずれも per-cell/per-agent tie-breaker + **順序固定 reduction** で決定論（parallel_guide.h の rand() レース墓標）。Jacobi 型バッチ最適化は禁止（Gauss-Seidel に 4/4 敗北）— 並列区間は独立 read-only 計算に限る。
3. single-writer 表（§1.4 の各フィールドコメントが正）: 1 フィールド 1 writer。唯一の明示例外は `GuidePath.cursor`（fast が単調前進のみ）。slow が書く場・容量は back buffer 書き込み + epoch 境界 swap の世代規約（§4.3）に従う。例外を増やす PR は INTERFACES.md の改訂とレビューを要する。
4. 各層が読んでよいもの: exec は FleetState+staged のみ（GuidePathPool を読まない — thin 維持）。fast は Φ場を guide_follow 経由の焼き込み済みコストとして読む（場の生データを毎 step 参照しない）。slow は ledger/fleet の const 参照のみ。

### 1.6 決定論ポリシー

- **乱数**: `base_seed` から splitmix64 で `seed_for_agent(i)` / `seed_for_cell(c)` を派生。`rand()`/`std::random_device`/グローバル RNG は全面禁止（CI の grep guard テストで機械的に落とす）。
- **タイブレーク**: PIBT の押し出し順・同コスト path 選択・admit/evict の同点はすべて `tie_seed` による安定順序。イテレーション順は agent id 昇順か seed ソート順のどちらかに固定し、`unordered_map` 走査順に意味を持たせない。
- **壁時計**: 意思決定への wall-clock 混入は禁止。予算は **work-unit（展開ノード数・処理 agent 数）が第一義**で、`core/deadline.h` の壁時計チェックは安全網（発火したら「そこまでの work-unit 数」= cut を記録して打ち切る）。exec の soft-budget（§3.5）も同じ規約に従う。replay は記録された work-unit cut を再適用するため byte-identical になる。
- **replay 可能性**: `tests/harness/replay.h` が episode 入力（map, task 到着列, delay 列, 各 call の work-unit cut）を記録・再生。golden テストは同一入力 2-run の全出力 byte-diff ゼロを CI で常時確認。
- **並列決定論**: fork-join 区間の出力は「スレッド数に依存しない」ことをテストで担保（1 スレッド実行と 24 スレッド実行の byte-diff ゼロ、`rovnou.det.threads`）。

### 1.7 憲法（rovnou/docs/CONSTITUTION.md — 全 PR が遵守）

1. **frozen config**: 設定は `core/episode_config.h` の `EpisodeConfig::resolve()` で episode 冒頭に 1 回だけ解決。ループ内 `getenv`・文字列比較・map lookup は禁止（−40% 級事故 2 件の墓標。guard テストが機械的に落とす）。
2. **default-OFF**: 全機能は env-gate（dev）/ per-map pin（ship）で default-OFF。ゲート OFF 時に incumbent が byte-identical であることが merge 条件。
3. **single-writer**: 1 状態 1 writer。例外は INTERFACES.md 改訂を伴う場合のみ。
4. **no resident threads**: call をまたぐスレッド・バックグラウンド solve は禁止。並列は call 内 fork-join（§1.5 規則 2 の 3 箇所）、決定論テスト付き。
5. **telemetry 同梱**: telemetry のないモジュールは merge 不可。counters + [Knobs] バナー + verify_knobs 登録 + kill criterion（どの数値がどうなったら SEAL するか）を実装と同一 PR で。
6. **ログを検証、スコアを信じない**: 判定は frozen-binary paired A/B + カウンタで行う。スコア単独の差は証拠でない。
7. **supply-first**: K を触る変更は SupplyLedger の supply_ratio を必ず併記。admit-slow/evict-fast の非対称を壊さない。
8. **pipeline 契約**: agent-time を空ける系のレバーは CommitPipeline の正準 4 KPI（commit_cadence_ticks / staged_depth_p50 / admission_per_tick / empty_queue_ticks）の変化を示せなければ NULL と推定する。
9. **framework 隔離 + stdlib-only core**: framework 型は adapters/ の外に出さない。`core/` は stdlib-only の純粋ヘッダを維持する。`default_planner/*`・`dp_fork/*` へのシンボル依存ゼロ（link テストで担保）。
10. **決定論**: §1.6 全項。golden replay の diff が出た PR は理由の特定まで merge 不可。
11. **kill criterion 必須**: すべての stage/実験に事前定義の kill 条件。判定は ≤10-20 分で下せる測定設計にする。計画文書に暦日・工数を書かない。
12. **メモリ予算**: 前処理成果物は eval box 30 分で再構築可能なものだけ（9.3GB all-pairs は box 生成、LFS ~10GB を圧迫しない）。CPU-only 64GB インスタンスでも全機能が成立すること（gpu/ は純 optional）。

### 1.8 最初のファイル着手順（参考）

`telemetry/knobs_banner.h` + `core/episode_config.h` + `tests/determinism/`（測定の宗教の移植）→ `core/fleet_state.h` + `adapters/env_snapshot.h` → `tests/harness/arena.h`（multi-tick/STOP/delay の忠実 sim）→ `fast/causal_pibt.h`（iterative 化 + arena で fleet 5000 の stack 安全テスト）→ `mid/supply_ledger.h` + `kstar_controller.h` の順。static/ の tiered oracle は arena テストが on-demand tier で回るため並行着手可能。

---

## §2 テレメトリ・計測・ログ

rovnou の最初の成果物は planner でも scheduler でもなく、**計測基盤そのもの**である。incumbent 側で確立した計測宗教（`scripts/verify_knobs.py` / `src/dp_fork/trace.h` / `tests/runtime_tuning_guard_test.sh`）を rovnou のネイティブ設計として移植し、**M0 = テレメトリ + ハーネス**を planner コード 1 行より先に完成させる。

### T-0. 設計目標 — 「計測が機能に先行する」

1. **Measurement before features.** 二条件法則（検証済みコンパス × 永続次元）の下では、コンパスなしに作ったレバーは測定不能＝出荷不能。rovnou の全レイヤ（slow / mid / fast / exec）は、対応するカウンタとレジャー列が先に存在しない限りマージしない。M0 の完了条件は「mode=null の planner（全員 W、`LORR_ROVNOU_MODE=null`）でエピソードを回し、下記の全カウンタ・レジャー・コンパス系列・リプレイ記録が出る」こと。
2. **OFF 時ゼロコスト（観測者効果ゼロ）.** 反面教師は実測済みの −40% 級事故 2 件:
   - guide-A* ノード展開ごとの `getenv`（`StaticGuide::requested()` 経由、−40%級（iron_mini 実測 −42%）。`tests/runtime_tuning_guard_test.sh` 末尾に REGRESSION PIN として grep 固定済み — `static const int env_v` キャッシュが外れたら guard が落ちる）。
   - PIBT 呼び出しごとの env 読み。
   原則: **env / 文字列操作はエピソードあたり 1 回**。rovnou は起動時に全知見を `EpisodeConfig`（`core/episode_config.h::resolve()`、immutable — §1.4 の正本）へ凍結し、ホットパスは bool / int メンバ参照のみ。加えて 2 段ゲート:
   - **コンパイル時レベル** `ROVNOU_TELEM_LEVEL`（0=counters のみ / 1=+ledger / 2=+trace）。レベル外の emit 呼び出しは `if constexpr` で消滅し、payload 構築コードごとコンパイルアウトされる。
   - **ランタイムゲート**は `trace.h` の `emit()` 契約を踏襲: OFF なら**I/O もアロケーションも RNG 読みもゼロ**で即 return。payload 構築は `selected(agent,tick)` 相当の先行ゲートで守る（`src/dp_fork/trace.h:328` の `selected()` パターン）。
3. **OFF = バイト同一.** `trace.h` 冒頭コメントの規約をそのまま契約化: 「OFF パスは RNG に触れず、決定分岐を取らない。したがって trace 無効の run は出荷バイナリとバイト同一」。rovnou 全体が `LORR_ROVNOU` default-OFF なので、この性質は rovnou 内部だけでなく**incumbent 経路の不変性**にも直結する（証明手順は T-2 参照）。
4. **決定性 by construction.** 墓標: `rand()` データレース（parallel guide、per-cell tie-breaker で修正）、LORR_ASYNC 939→0、Jacobi-FW 敗北。テレメトリ自身も決定性を壊してはならない — 集計カウンタはスレッドローカル蓄積 + fork-join の join バリア時マージ（mutex 直列化はイベント trace の DEV 経路のみ、`trace.h` の `sink_mutex()` と同じ理由づけ）。書き出しは call スレッド上でウィンドウ境界 flush（常駐 writer スレッドは持たない — 憲法第4条）。

### T-1. 構造化イベントスキーマ

`trace.h` の JSONL 形式をそのまま採用（ツール資産 `scripts/trace_view.py` 系を流用可能にするため、キー名も互換にする）:

```json
{"tick":T,"agent":A,"layer":"L","subsystem":"S","event":"E","data":{...}}
```

- 固定キー 6 個。`layer` は §1.1 の正準層語彙 ∈ {`slow`,`mid`,`fast`,`exec`}（trace が出るのは実行時層のみ; `static` は preprocess ログ側）。`subsystem` は層内の機能単位 ∈ {`demand`,`supply`,`pipe`,`kstar`,`guide`,`field`,`capacity`,`compass`,`pibt`,`gostop`,`delay`,…}。`event` は各 subsystem の固定語彙。`data` は event ごとに固定キーの平坦オブジェクト。新イベント追加 = スキーマ表（`rovnou/docs/TELEMETRY_SCHEMA.md`）への追記 + パーサテスト追加が必須。
- **3 クラスを厳密に区別する:**
  | クラス | 粒度 | コスト | 出口 |
  |---|---|---|---|
  | **counters** | 層×subsystem×キー、ウィンドウごとに集計 | O(1)/イベント、常時 ON 可 | 周期的な 1 行サマリ（`[ROVNOU:CTR]`） |
  | **traces** | (agent,tick) 単位 JSONL | 高い、サンプリング必須 | `LORR_ROVNOU_TRACE_OUT` |
  | **episode summaries** | エピソード末尾 1 回 | ゼロ同然 | `[ROVNOU:EPI]` 1 行（bench パーサの一次入力） |

**全レイヤが必ず emit するカウンタ（M0 の受け入れリスト）:**

| layer / subsystem | counter | 根拠（測定済み機構） |
|---|---|---|
| `mid`/`supply` | `supply_required` / `supply_processed` / `supply_admitted` / `supply_evicted` | guide-path 供給がメカニズム、K* は読み値（orz K 1200→1800 NULL: processed/required 55%→8%）。K* コントローラの admit ゲートはこのカウンタを直接読む。名称は §1.4 SupplyLedger・§5 M2/M3 expect と同一（正準名） |
| `mid`/`pipe` | `commit_cadence_ticks`（実効 replan 周期） / `staged_depth_p50`（+ `staged_depth_mean`/`p10`） / `admission_per_tick` / `empty_queue_ticks` | errand look-through 墓標: agent-time を解放しても commit/staging パイプラインが吸収。正準 4 KPI（§1.4 CommitPipeline / §3.1.2 / §5 M5 expect と同一名）は常時可視でなければ再発する |
| `fast`/`pibt` | `pibt_push_depth`（ヒストグラム、上限バケット=depth guard 発火） / `work_counter_exhausted` | causalPIBT 再帰は fleet 3600 で worker スタック溢れ（`pibt_depth.h` の教訓）。NMS の work-counter 有界 push（1000-3000）を移植する以上、枯渇回数は一次 KPI |
| `exec`/`gostop` | `stop_reasons` = `{delay, safety, order, queue_empty}` の 4 分計 + `go_rate` | [BTPGSCAN]: STOP の 99.5% は planner 計画の W。exec 軸の EV ~0 を「常に確認できる」状態を保ち、rand の 10x STOP 増幅（go_rate 75%）だけを例外検知する。分類は §3.3.1 の STOP 4 原因と 1:1 |
| `slow`/`field`,`capacity` | `field_age`（field 最終更新からの tick 数） / `capacity_error`（領域容量の予測 vs 実現完了の誤差） | open-map fallback（region partition + 実測 regional capacity）の較正誤差はコンパス前提。`capacity_error` は c_eff 補正の検証ゲート（§3.2.3(c)）の判定計器を兼ねる。誤差が発散した field は使用禁止のはず — 見えなければ黙って腐る |

カウンタは**ウィンドウ境界（planner 呼び出しごと）で 1 行 flush**。per-tick の JSONL 化はしない（T-5 の予算参照）。

### T-2. [Knobs] バナー契約 + verify_knobs 登録

`scripts/verify_knobs.py` ヘッダの規約（2026-06-11 事故: docker `-e` パススルー漏れで丸一日の A/B が同一構成ノイズ化 → 「黙って不発のアブレーションを構造的に不可能にする」）を rovnou でも第一級とする。

- **ノブ体系:** マスターゲート `LORR_ROVNOU`（opt-in, default OFF）+ 運転モード `LORR_ROVNOU_MODE ∈ {null, shadow, live}` + レイヤ別 `LORR_ROVNOU_SLOW` / `LORR_ROVNOU_MID` / `LORR_ROVNOU_FAST` / `LORR_ROVNOU_EXEC`（各 opt-in。旧称 `_SCHED` は `_MID` に改名 — sched は mid 配下の subsystem）。値ノブ（`LORR_ROVNOU_TRACE_*` 等）はバナー検証対象外の bench パススルーのみ、という incumbent の区別（`LORR_CONG_W` 前例）を踏襲。全ノブの正準表は §6.1。
- **単一ゲート原則:** 各ノブは `rovnou::Gates::xxx_enabled()` を**唯一の**判定点とし、バナーはその同じ関数を呼ぶ（`onoff("rovnou", Rovnou::enabled())` パターン、`src/TaskScheduler.cpp` 前例）。バナーが「env の意図」と「コードの実効値」を同時に語れるのはこの構造のときだけ。
- **登録:** `KNOB_MAP` へ `"LORR_ROVNOU": ("rovnou", False, "opt-in")` 以下レイヤ別を全登録。将来 per-map pin が入ったら semantics を `"map"` に昇格（`LORR_PHI` 前例）。`verify_knobs.py --self-test` が新エントリを含んで green であること。
- **guard-test greps:** `tests/runtime_tuning_guard_test.sh` に rovnou ブロックを追加し、誕生登録一式を grep で固定する（`LORR_DYN_FLEET` ブロックが雛形）:
  1. `std::getenv("LORR_ROVNOU")` がゲートヘッダに存在
  2. `scripts/bench.sh` に `-e LORR_ROVNOU \` パススルー
  3. `verify_knobs.py` の KNOB_MAP エントリ
  4. バナー `onoff("rovnou", ...)` 行
  5. **ホットパス getenv 禁止 pin**: rovnou ソースに対し「`getenv` はゲート/`episode_config` ヘッダ以外に出現しない」ことを grep で強制（`grep -rn 'std::getenv' rovnou/ | grep -v episode_config` が空）。
- **OFF バイト同一の証明手順（マージゲート）:**
  1. 同一バイナリ（frozen binary compare — スコア比較禁止、`feedback_verify_logs_not_scores`）で、`LORR_ROVNOU` 未設定 run と rovnou 追加前コミットの run を同 seed 実行。
  2. 出力の actions/paths ダンプを `sha256` 比較で一致確認（tasks 数の一致では不十分 — バイト同一が定義）。
  3. `verify_knobs.py --expect run.log "rovnou=off,..."` で全 rovnou ノブが OFF 表示であることを機械検証。
  4. この 3 点を `rovnou/tests/off_identity_test.sh` として ctest 化（`rovnou.off_identity`）し、以後の全 PR で回す。

### T-3. Ledger — 全 agent-tick を説明する会計 + コンパス系列

- **WaitCode 分類の移植:** `src/dp_fork/trace.h` の 11 コード排他分類をそのまま持ち込む — `FORWARD / PARKED / IDLE / DLY-SELF / EXEC-STOP / HEADON / DLY-AMP / QUEUE / ROT / DEADHEAD / WAIT-PLAN`。特に:
  - `PARKED` は必須（room 崩壊 = spatial congealing の一次観測子。crowded 51.5→66.6% → plan idle 54.9→74.2%。parked 配置レバーの計測にはこの分離が前提）。
  - `WAIT_PLAN` は FORWARD に落とさない（trace.h コメントの通り、計画済み W は最大の損失チャネル）。
  - `classify_wait` の固定優先順位（排他性）と `static_assert(enum 数 == kWaitCodeCount)` のコンパイル時防護をそのまま移植。
- **総和不変量:** ledger は `Σ_codes count = total agent-ticks = fleet × ticks` を**ユニットテストで**保証する（`rovnou.unit.ledger_sum`）。1 tick でも未分類があれば会計として無効。ダンプは trace.h の教訓通り**周期 emit が正**（static destructor のストリーム破棄順は信用しない）: `[ROVNOU:LEDGER] total=... FORWARD=... ... loss_pct=...` を N tick ごと + 最終行。
- **コンパス系列（第一級）:** ウィンドウ完了数コンパス（within-run corr 0.91-0.97 で検証済み、AE-0）を専用系列 `[ROVNOU:COMPASS] window=W done=N cum=M` として planner ウィンドウごとに必ず emit。全ゲート判定・全 A/B の目的変数はこれ（`numTaskFinished` 系、Score ではない）。
  - **注意（未検証領域の明示）:** コンパスの検証は within-run のみ。**候補間 / K 間の判別力は未検証** — rovnou で K* 制御にコンパスを流用する前に必ず G-K 較正ゲートを通す。較正ゲートの判定式・閾値・sweep 点は **§5.2（G-K）に登録済み・固定済み**であり、残課題は「最初に回す map の選定」のみ（§6.3）。

### T-4. リプレイ / トレースキャプチャ — フレームワーク非依存の再現

arena-sim の教訓（凍結 `arena_sim.h` 上のアダプタで AE-0 較正が成立した / actualPaths からのフロー再構成は誤り、生 pose を使う）を設計に昇格する:

- **記録（capture）:** `LORR_ROVNOU_RECORD=path` で、エピソードの決定的再現に必要十分な入出力を JSONL で記録する:
  - **inputs:** 初期状態（map ハッシュ、agent 初期 pose）、tick ごとの task reveal、tick ごとの delay reveal（tick+1 開示のタイミングごと）、planner 呼び出し境界（tick と budget）、各 call の work-unit cut（§1.6）。
  - **outputs:** tick ごとの per-agent コマンド（staged queue 差分 + exec の GO/STOP）。
- **リプレイ:** `rovnou/tests/harness/replay.h` は記録ファイルだけを入力に、**フレームワーク（CompetitionSystem/Simulator）なしで**エピソードを再走できる。rovnou は独立 CMake サブプロジェクトなので、リプレイヤは rovnou の world-model 実装 = `tests/harness/arena.h`（多 tick アトミック action、安全バブル衝突、delay 適用規則）を直接使う — これが world-model の適合性テストを兼ねる。
- **golden-trace 回帰:** 代表エピソード（小マップ短尺 × 数本）の記録を `rovnou/tests/golden/` にコミットし、CI で「replay 出力 == 記録出力」をバイト比較（`rovnou.golden.*`）。planner/exec の変更が意図せず決定性や world-model を壊したら即 red。rovnou のコード変更で golden が変わるのは**意図した挙動変更のみ**であり、その場合は golden 更新をレビュー対象 diff に含める。
- **microscope 連続性:** 記録フォーマットのキーは trace.h の `exec_layer_data`（x,y,ori,cmd,indelay,counter,goal）と互換にし、T3 replayer / `scripts/microscope_*.py` の解析資産を再利用可能にする。

### T-5. ログ予算・サンプリング・解析ツールチェーン

- **予算の算数:** 最悪 60,000 ticks × 10,000 agents = 6×10⁸ agent-ticks。1 レコード ~120B の全量 trace は ~70GB で不可能。よって:
  - **counters/ledger は常時 ON 可**（メモリ O(層×subsystem×キー) 固定、出力はウィンドウごと 1 行 → 60k tick / 250ms cadence でも数万行）。
  - **trace はサンプリング必須**: `LORR_ROVNOU_TRACE_AGENTS=csv|auto|all` + `LORR_ROVNOU_TRACE_TICKS=start:end` + `LORR_ROVNOU_TRACE_OUT=path`（`trace.h` の `Config`/`should_trace` を移植 — agent 集合 × tick 区間の純関数ゲート、パース 1 回/プロセス = `EpisodeConfig::resolve()` 内）。既定の運用形は「agent 数個 × 数百 tick」。
  - **決定的打ち切り:** trace sink はサイズ上限（既定 1GB、`LORR_ROVNOU_TRACE_MAX_MB`）で**決定的に**打ち切り、打ち切り事実を `[ROVNOU:TRACE] truncated=1` としてエピソードサマリに残す（黙って欠けるログは事故のもと）。events JSON ~23k cap がログアーティファクトだった前例の再発防止。バックプレッシャー依存の drop はタイミング依存 = 非決定なので**禁止**（golden-trace バイト比較と両立しない）。
- **解析ツールチェーン（`rovnou/bench/` — ファイル集合は §1.2 ツリーと同一の 3 点）:**
  - `bench.py` — incumbent の fast-bench 流儀を移植: S 分割 × 複数 seed の**ペア A/B**、符号検定（seed ノイズ sd≈1.9% 前提で 8-seed sign test を既定）、目的変数はコンパス系列（numTaskFinished）のみ。frozen-binary paired A/B の実行器を兼ねる（旧案 paired_ab.sh はこの中に吸収）。
  - **--expect 契約:** 全 bench 実行は `verify_knobs.py --expect` を両アームに必ず通す（アーム構成の機械検証なしの A/B は無効データとして扱う）。`--build-stamp` で git hash 一致も検証。
  - `ctr_view.py` / `ledger_view.py` — `[ROVNOU:CTR]` / `[ROVNOU:LEDGER]` 行のパーサ + ウィンドウ系列プロット。KPI（supply_processed/supply_required、pipe の empty_queue_ticks、compass）を 1 画面で並べる。
  - **反復規律:** 判断は 10-20 分以内（`feedback_iteration_speed`）。bench の最小形（小マップ、3 分）で方向を決め、box ゲートは勝ち筋のみ。計画文書に日付・工数を書かない。

### T-6. M0 完了ゲートと kill criteria

**完了条件（全部 green で初めて planner 実装に着手）:**
1. **mode=null**（`LORR_ROVNOU_MODE=null`、全員 W）のエピソードで T-1 全カウンタ + T-3 ledger（総和不変量テスト green）+ compass 系列が出る。（§5 M0 の ON smoke は mode=shadow — どの exit をどのモードで測るかはこの 2 行が正本）
2. `off_identity_test.sh`（T-2）green — LORR_ROVNOU OFF で incumbent バイト同一。
3. guard-test rovnou ブロック + `verify_knobs.py --self-test` green。
4. golden-trace 1 本が record→replay バイト一致（T-4）。
5. ホットパス getenv 禁止 grep green + trace ON/OFF のスループット差が測定ノイズ内（観測者効果ゲート: 8-seed paired で p>0.1）。

**kill criteria:** 観測者効果ゲート（5）が落ち続ける計測機構は、機能ごと縮退させる（サンプリングを狭める / コンパイルレベルを下げる）— 計測のために本番性能を売らない。counters が本番負荷で 1% 超のオーバーヘッドを示したら、その counter はウィンドウ集計からエピソード集計へ降格。

本節の残課題（open questions）は §6.3 に統合した。

---

## §3 実行意味論と delay 機構

本節は rovnou の「毎 tick で動く部分」の契約を定義する。前提となる実測事実（このリポジトリで測定済み）:

- **executor 軸の throughput 上振れは ~0**。[BTPGSCAN] で STOP の 99.5% は planner が計画した W であり、executor が救える候補は ~2/tick。したがって rovnou の executor は「薄い裁定器」であり、独立した最適化層ではない。
- ただし **「executor は消える」とは主張しない**。競合セルでの順序裁定という退化した裁定器は必ず残る（§3.3）。旧設計図（REDESIGN_FROM_SCRATCH.md §3 の「executor 層は消滅」）はレビューでこの点を修正済み。
- **time-window 予約層は条件付き・最後**。実測の throughput EV が無く、コミット済みブロック内部の再交渉は構造的に不可能（§3.4。着手トリガの正本は §5.1 M6 entry）。
- **hot-path 事故 2 件**（getenv per A* node / per PIBT call、−40%級（iron_mini 実測 −42%））を憲法とし、毎 tick 経路は allocation-free / getenv-free（§3.5、guard-test §3.6）。
- 本節の fast 層（反復 causalPIBT・commit 組立）は **planner call 内（min_comm cadence）でのみ**走る。毎 tick 呼ばれるのは exec/ の裁定経路のみ（§1.1）。

### 3.1 ネイティブ 3–10 tick 物理モデル

#### 3.1.1 動作中状態の表現

フレームワークの物理: 全アクション（FW/CR/CCR/W）は `max_counter d = 3–10 tick` のアトミック動作。開始したら切替不能、STOP は動作途中で一時停止するだけ。rovnou はこれを一級の型として持つ:

```cpp
// core/types.h
struct ActionState {
  Cell        loc;          // 動作開始時セル
  Orientation ori;          // 動作開始時向き
  Action      act;          // FW / CR / CCR / W / NONE(idle)
  uint8_t     counter;      // 経過 tick（STOP/delay 中は進まない）
  uint8_t     max_counter;  // この instance の d（アクション種別ごと）
  Tick        started_at;   // 開始 tick（KPI/replay 用）
};
```

不変量（arena と property test で強制）:
- `counter < max_counter` の間、エージェントの幾何占有は「開始セル＋遷移スイープ」の安全バブルで固定。**動作中の reroute は表現不能**（型レベルで staged-queue 空間契約を守る）。
- `counter` は GO の tick のみ進む。STOP（delay 含む）は counter を凍結し、`t_finish` を後ろへずらすだけ。
- `max_counter` はアクション種別×instance の定数。episode 冒頭に frozen `EpisodeConfig` へ焼き込み、内側ループでの再解決はしない。

#### 3.1.2 コミット窓（commit window）と staged-queue 契約

planner は wall-clock `min_comm`（250–5000 ms、100 ms = 1 tick）毎に呼ばれる。1 アクション = d tick なので、**次の planner 呼び出しまでキューが枯れない最小 staged 深さ**は:

```
steps_min = ceil( min_comm / (100ms × d) ) + 1        // +1 = 呼び出し境界の端数保険
steps_commit = steps_min + slack_steps(p̂, E[dur])     // delay マージン（§3.2.3(b)）
```

staged-queue 契約（フレームワーク仕様の言い換え、rovnou API の公理）:
1. **空間契約**: staged queue はセル列＋向き列を固定する。executor は re-time（GO を遅らせる）はできるが reroute は絶対にできない。
2. **planner の W は温度ヒント**: W は「この tick は動くな」という時刻上の希望であり、空間契約ではない。executor は安全なら W を尊重する義務はない — ただし §3.3 の通り STOP の 99.5% は計画済み W なので、既定挙動は「W をそのまま実行」。
3. **コミットは閉じたブロック**: 一度 staged した prefix は次の commit 境界まで確定。ブロック内部の renegotiation は無い（これが §3.4 の窓予約層を「条件付き」に落とす構造的理由）。

**pipeline 契約（errand look-through の墓標を法制化）**: agent-time を浮かせてもコミット/staging パイプラインが吸収して NULL になる（ELT: mechanism PASS / e2e NULL）。よって正準 4 KPI を counters（`[ROVNOU:CTR]`）に常設する — `commit_cadence_ticks`（実効 replan 周期）、`staged_depth_p50`（+ `staged_depth_mean`/`p10`、枯渇監視）、`admission_per_tick`（コミット採用 action 数/tick）、`empty_queue_ticks`（枯渇 tick 数）。fast 層のどの改善もこの 4 KPI が同時に動かない限り「効いた」と主張しない（憲法第8条、§1.4 CommitPipeline）。

#### 3.1.3 予測状態（predicted state）と delay マージン

中間層・遅い層は「tick t+h に誰がどこに居るか」を必要とする。rovnou の予測器（`core/predict.h` — §1.2 ツリー参照。allocation-free の純関数で、可変状態の writer を持たない）:

```cpp
// core/predict.h — allocation-free、staged queue の走査のみ
struct PredictedState {
  Cell  loc;
  Tick  t_nominal;   // delay ゼロ仮定の到達 tick
  Tick  t_late;      // t_nominal + delay_margin(h)（P90 分位、§3.2.3(a)）
};
PredictedState predict(AgentId a, Tick h);  // staged queue + ActionState.counter から決定的に計算
```

- `t_nominal` = 残り counter ＋ staged アクション列の d 合計。
- `delay_margin(h) = quantile_{P90}( 遅延総和 | horizon h, p̂, dur 分布 )` — オンライン推定（§3.2.2）から引く。choke セル（1-wide 回廊・door）での占有判定は `t_late` を使い、open セルは `t_nominal` を使う（悲観の使い分け。全面 P90 は容量を不当に削る）。

### 3.2 Delay 機構

#### 3.2.1 per-agent delay 状態（tick+1 reveal からの追跡）

delay イベントは発生の**翌 tick に開示**される。executor は毎 tick 呼ばれるので、開示を最初に観測するのは executor の per-tick 経路:

```cpp
struct DelayState {
  bool  active;            // 現在 delay 中か（framework 開示）
  Tick  started;           // 開示 tick − 1 = 真の発生 tick
  Tick  observed_len;      // 進行中の経過長
  // 統計（推定器へ供給）
  uint32_t episodes_done;  // 完了した delay 回数
  uint64_t exposure_ticks; // delay 可能だった tick 数（分母）
};
```

- 「nested delay 無し」の仕様により、`active` 中は新規イベントを数えない（exposure からも除外）。
- delay 終了は「開示が消えた tick」で確定し、`observed_len` を duration サンプルとして推定器へ push。進行中の打ち切りサンプル（censored）は duration 推定に**下限情報としてのみ**使う（長時間 delay 1–200 tick の裾を過小評価しないため）。

#### 3.2.2 オンライン delay-rate 推定器（runtime identification）

instance は `p = 0.0005–0.02`（bernoulli / poisson）×`duration 1–200`（uniform / gaussian）の 4 組合せ×40 倍レンジで変わり、eval は env を一切セットしない。**map 毎 pin では足りず、走行中の同定が必須**。

- **発生率 p̂**: Beta(α₀, β₀) 事後。`p̂ = (α₀ + Σ events) / (α₀ + β₀ + Σ exposure)`。事前は広め（α₀=1, β₀=200 ≒ p=0.005 中央、数百 tick で実測に収束）。bernoulli/poisson の判別は fleet 全体の同時発生数の分散/平均比（poisson なら ≈1 のまま、bernoulli 固定 p なら二項で <1）で行うが、**実務上 p̂ と E[dur] が合っていれば下流はほぼ不変**なので判別は診断 KPI 止まり。
- **duration 分布**: 完了サンプルの逐次 (mean, var) と、固定サイズ（256 個）リングバッファからの経験分位。uniform vs gaussian の判別はモーメント法（uniform なら var ≈ (b−a)²/12 と range の整合）で行い、**P50/P90 分位テーブル**だけを下流 API として公開する（分布族は裾分位の内挿にのみ影響）。
- **凍結と更新周期**: 推定器の更新は毎 tick（O(1)、accumulator のみ）だが、下流が読む値は**slow 層の周期（~100–500 tick、既定 ~100）でスナップショット凍結**。毎 tick 値が揺れると場・容量が ephemeral になり two-condition law の持続次元を自分で壊すため。

#### 3.2.3 推定値の 3 つの供給先

(a) **予測状態**（§3.1.3）: `delay_margin(h) = P90[ Binomial(h, p̂) × dur ]` の近似（`h·p̂·E[dur] + z·√(h·p̂)·dur_P90` の閉形式、テーブル 1 本）。choke 判定のみ悲観分位。

(b) **コミット組立の slack**: `slack_steps = ceil( steps_min × p̂ × E[dur] × safety(=1.5) / d )`。delay が多い instance ほど staged を深く積み、planner 呼び出し間のキュー枯渇（= 全 STOP）を防ぐ。上限は work-counter bound（NMS 移植: staged 総量 1000–3000）でクリップ — 深すぎる staged は commit 境界の再決定自由度を殺す。

(c) **混雑容量の希薄化**: delay は実効容量を削る。回廊/地域 r のサービス率補正:

```
c_eff(r) = c_nominal(r) / (1 + p̂ · E[dur])      // 平均滞留の M/G/1 的一次補正
```

これを slow 層の flow 容量と K* コントローラの admit 判定に渡す。**崩壊法則の delay 項**（room: delay×TPG 連鎖、最重 delay0.01 / rand: 10x STOP 増幅）はここで場に反映される — delay の重い instance では自動的に K* が下がり、congealing の入口を絞る。なお room ラチェットの根因は delay×TPG でなく spatial congealing（TPG-free replay で −67% 再現）なので、この補正は「入口を絞る保険」であり、ratchet の治療は parked-depot-drift 側（§1.2 `mid/kstar_controller.h` と §5 M3）が担う。
- **検証ゲート / kill 条件（この補正のための専用ゲート）**: 判定計器は `capacity_error`（§2 T-1 slow 行 — 領域容量の予測 vs 実現完了の誤差）。補正 ON アームで `capacity_error` が paired A/B で有意に縮まない map では、この補正を **per-map pin で OFF**（`c_eff` は保険であって前提ではない — 縮まない map に押し付けない）。全 map で縮まなければ補正自体を SEAL し、K* admit は supply gate 単独で駆動する。

### 3.3 GO/STOP 裁定 — 薄い executor

#### 3.3.1 設計原則: default GO

実測の真実: STOP の 99.5% は planner 計画済みの W（[BTPGSCAN]）。executor が「賢く」なる余地は測定上ほぼゼロであり、executor に最適化を持ち込むことは禁止。**既定は GO**、STOP は以下 4 種のみ（= counters の `stop_reasons` 4 分計と 1:1、§2 T-1）:

1. **(i) delay — framework 開示の delay**: 強制。裁定不要、DelayState 更新のみ。
2. **(ii) safety — 幾何安全 veto（1-step lookahead）**: 次 tick の遷移スイープの安全バブルが、他 agent の「現在占有 ∪ delay 込み予測占有（t_late）」と重なるなら STOP。フレームワークの衝突→強制停止に先回りする最小限の防波堤で、目的は throughput でなく**衝突ペナルティと force-stop の回避**。
3. **(iii) order — 競合セルの順序裁定（退化 arbiter — これは消えない）**: 2 本以上の staged queue が同一セルを近接時刻で通るとき、どちらが先に入るかを決める最小の in-block 裁定。ここに TPG のような大域順序グラフは作らない — per-cell の局所競合集合のみ。
4. **(iv) queue_empty — staged queue 枯渇**: agent の staged queue に実行すべき action が無い（pipeline 失速の直接観測子）。executor は W を出すしかない。これは exec の欠陥ではなく mid/pipe の供給不足シグナルであり、`empty_queue_ticks` KPI（§3.1.2）と対で読む。

#### 3.3.2 裁定順序: front-only GO の priority inversion を構造的に排除

**rand の教訓（COLLAPSE LAW / EXEC-STOP）**: rand は STOP 10x 増幅（go_rate 75%）の唯一のマップで、根因は**訪問順 priority inversion** — キュー先頭（訪問順で先）にしか GO を出さない裁定は、先頭が delay で止まった瞬間に後続全員を巻き添えにする。治療は **安全な順序外 GO（LORR_EXEC_BYPASS の教訓）**: 訪問順に関係なく、安全性が証明できる agent には GO を出す。

rovnou はこれをネイティブ実装する:

```
per tick:
  1. 全 agent 仮 GO でスイープ占有を固定サイズ conflict grid へ書く（O(N)）
  2. 競合ゼロの agent → 即 GO（順序概念なし = bypass が既定）
  3. 競合セル毎の局所集合のみ裁定:
       勝者 = soonest-to-clear（残り counter 最小 → 通過後すぐセルを空ける）
       tie → agent id（決定論）
       delay 中の agent は自動的に敗者（predecessor を待たない）
  4. 敗者 STOP、勝者 GO — 敗者の staged queue は不変（re-time のみ）
```

- 「soonest-to-clear」は work-conserving（セル占有時間の総和最小）であり、plan 順・優先度順ではない。これが inversion の薬。
- **per-map pin**: 裁定 policy が測定上意味を持つのは rand のみ。他マップは policy を単純 tie(id) に固定してよい（map_signature dispatch で pin、既定は bypass 有効 — 安全側で挙動同一のため）。
- **KPI**: `go_rate` / `stop_reasons{delay, safety, order, queue_empty}` を counters（`[ROVNOU:CTR]`）に常設。sanity gate: 計画済み W 比率が [BTPGSCAN] の 99.5% オーダーを再現しない実装はバグ。

#### 3.3.3 executor がやらないこと（禁止リスト）

- reroute・W の作為的スキップによる「先回り」（空間契約違反 / planner の温度ヒントの越権）。
- 大域順序グラフ（TPG）の構築・修理（frozen-arm 実測: fires=0, −0.55% = inert）。
- 混雑や目的関数を見た裁定（selection ceiling の再侵入口になる）。

### 3.4 time-window 予約層 — 条件付き、最後

**レビュー評決**: 直接の throughput EV は測定上ゼロ。かつコミット済みブロック内の renegotiation は構造的に不可能（multi-tick アトミック + staged 空間契約）なので、「delay を slack が吸収して順序概念が消える」という初期構想（REDESIGN_FROM_SCRATCH.md §3）は**ブロック内では成立しない**。正当化は (a) §3.3 arbiter の簡素化、(b) 高 K 時の安全性の言明可能性、のみ。

- **建設トリガ**: **正本は §5.1 M6 の entry 行**（M1–M5 決着 AND 2 トリガ: `staged_depth_p50 ≥ 2×steps_min` の恒常観測、かつ per-map pin 後も `stop_reasons{order}` により go_rate<85% のマップが残存）。本節はその参照であり、条件をここで再定義しない。
- **最小実装（MVP、M6 entry 成立時のみ）**:
  - 予約 = セル毎 `[t_in, t_out]` 窓。**slack は open セルのみ**に付与、choke セル（1-wide/door）は slack ゼロ = 厳密順序のまま（choke に slack を積むと容量が直接消える — room door 律速の実測と整合）。
  - delay は open セルの slack を消費して伝播を減衰。slack が尽きたら §3.3 の order-arbiter STOP へフォールバック（安全性の最終保証は常に §3.3 側）。
  - **renegotiation は commit 境界のみ**。ブロック内は読み取り専用。
- **kill 基準**（= §5.1 M6 の kill と同一）: paired A/B で `go_rate` 改善が throughput（完了数 compass）に変換されない、または fast 層 tick 予算超過が出た時点で封印（env-gate `LORR_ROVNOU_WINDOW` 既定 OFF のまま、以後この軸を再訪しない）。

### 3.5 失敗・タイムアウト時の挙動

フレームワークの規定: scheduler 遅延 = 旧割当継続 / planner 遅延 = staged queue 継続実行 / executor 遅延 = **全 STOP**。rovnou の対応:

- **planner deadline 超過 — 部分コミット採用**: コミット組立は agent 毎にインクリメンタルに閉じる。締切（work-unit 予算、§1.6）時点で完成している agent 集合のうち、**衝突整合が閉じた conflict group 単位**でのみ採用（半端な group を混ぜると group 内の相互整合が壊れる）。未採用 agent は stale staged queue を継続 — 空間契約が固定で §3.3 arbiter が毎 tick 安全性を保証するため、stale 継続は常に安全。採用はダブルバッファ swap（構築中プランを in-place で読ませない）。
- **scheduler timeout**: フレームワーク挙動（旧割当維持）に任せる。rovnou 側も割当テーブルをダブルバッファにし、完成時のみ swap — 部分書き込みが planner から見えることを構造的に防ぐ。
- **executor per-tick 予算 — 絶対に間に合わせる**: 全 STOP は最悪ペナルティなので、per-tick 経路は設計段階で有界化する:
  - **allocation-free**: 固定サイズ配列（N agent、conflict grid、per-cell 競合スロット）を episode 頭に確保。per-tick の heap 確保ゼロ・getenv ゼロ・string 操作ゼロ（hot-path 事故 2 件の憲法）。
  - 計算量 O(N + conflicts)、再帰なし（明示スタック反復 + work-counter bound — causalPIBT の fleet 3600 stack-overflow の教訓）。
  - **soft-budget 劣化モード（work-unit 定義）**: soft 予算は **work-unit（処理済み agent 数・競合処理数）で定義**する（§1.6 の規約 — GO/STOP 出力を壁時計依存にしない）。work-unit 予算を踏んだら「安全性が既に証明済みの agent のみ GO、残り STOP」で即 return。壁時計チェックは安全網としてのみ残し、発火したら「そこまでの work-unit 数」= cut を記録して打ち切る — replay は記録された cut を再適用するため byte-identical。保守的だが常に安全・常に期限内。発火は KPI で監視（恒常発火 = 実装バグとして扱う。劣化モード中の go_rate も監視 — priority inversion の再導入検知、§6.3）。

### 3.6 安全性テスト計画（= §5.1 の E2 ゲートの実体）

rovnou 自前ハーネス（`rovnou/tests/` + `tests/harness/arena.h`、既存 C++ テストとは完全分離）で、E2 の受け入れ条件とする。

#### 3.6.1 property テスト（arena を 3-tick + delay へ拡張して実施）

不変量（全テストで常時アサート）:
1. **無衝突**: 幾何安全バブルの重なりゼロ（フレームワークと同じ per-tick 判定を arena に複製）。
2. **無スワップ・無テレポート**・**アクション原子性**（counter 途中の loc/ori 変化なし、STOP は counter 凍結のみ）。
3. **空間契約**: executor 出力から復元した実現経路が staged queue のセル列の prefix であること（reroute 検出）。
4. **決定論**: 同一 seed × 同一 delay trace → byte-identical な action ログ（per-cell tie-breaker、固定走査順 — parallel_guide rand() race の教訓）。
5. **予算**: per-tick 経路の許容 tick 予算内完了＋ allocation ゼロ（§3.6.3 guard）。

**敵対的 delay 注入**: ランダムだけでなく adversary スケジューラを実装 — 各 tick、「STOP させると安全 veto / order 裁定が最も混む agent」（競合セル通過直前、choke 進入 1 tick 前、コミット境界当日）を優先して delay を差し込む（総量は p×dur の予算内）。狙いは §3.3 の裁定と §3.1.3 の t_late 判定の境界条件。

#### 3.6.2 決定論的 delay-replay ハーネス

- delay trace = `(tick, agent, duration)` 列をファイル化。**記録 → byte-identical 再生**を CI ゲート化（実行 2 回の action ログ diff ゼロ）。
- paired A/B は**同一 trace 固定**で実施（delay 乱数を交絡から除去 — seed noise sd≈1.9% の実測に対する分散削減）。
- 実 run からの trace 採取: LORR_TRACE 系の既存 tooling（scripts/trace_view.py 系）と互換の JSON を arena が読めるようにし、本番で見えた事故 tick を単体再現できる形にする（microscope 規律の移植）。

#### 3.6.3 fuzz とガード

- **パラメータ空間 fuzz**: p ∈ {0.0005, 0.002, 0.01, 0.02} × dur ∈ {1, 20, 200} × {bernoulli, poisson} × {uniform, gaussian} の全格子＋ランダム内挿で、小型ランダム grid の短エピソード（500 tick）を数千本。全不変量チェック。§3.2.2 推定器の同定誤差（p̂/p、E[dur] 誤差）もここで分布ごとに測る。
- **エッジケース定点**: 回転中 delay / commit 境界跨ぎ delay / 全 fleet 同時 delay / choke 100% 地形 / d=3 と d=10 の混在想定 / fleet 10,000 での明示スタック深度（overflow クラスの根絶確認、ASan）。
- **guard-test（hot-path 憲法の機械化）**: テストビルドで `operator new` フックと getenv フックを仕込み、`executor.tick()` 1 回あたり **allocation 0 件・getenv 0 件**を assert。違反はコンパイルが通っても CI RED。
- ASan/UBSan/TSan ビルドを `make -C rovnou test` の変種として常備（TSan は **PAR-1 着手前から**回し、決定論違反の早期検出に使う）。

#### 3.6.4 受け入れゲート（E2 — kill 基準込み。§6.2 統一ゲート表参照）

- GREEN 条件: §3.6.1–3.6.3 全通過 ＋ arena 上で delay ありの paired 比較（3-tick 物理 vs unit-speed 近似）が回帰なし。
- kill 基準: 敵対的注入下で不変量違反が設計修正 2 回で消えない場合、§3.3 arbiter を「全競合 STOP」の保守版へ退避して先へ進む（安全側へ倒して後続ゲートをブロックしない）。executor 軸に throughput を求めない、という本節の前提がここでも効く。

---

## §4 並列化と GPU 活用

本章は rovnou の並列実行モデルを定義する。憲法は二つ: **タイムスケールで並列化し、racing はしない**（selection ceiling: 候補間 corr<0.40、within-tick 選抜は死に筋 — 実測済み）、そして **call をまたいで生存するワーカースレッドは持たない**（憲法第4条、LORR_ASYNC 939→0 の墓標）。並列度は「同じ問題を速く解く」ためではなく「別のタイムスケールの問題を同時に進める」ために使い、その実行形はすべて **planner call 内（または 30 分 preprocess 内）の fork-join** である。

### 4.1 32 vCPU の使い方 — fork-join within-call モデル

評価機は 32 vCPU（EPYC 7R13、SMT — 物理 ~16 コア相当）。vCPU=SMT スレッドなので、メモリ帯域を食い合うワーカーを 32 本立てても物理 16 コア分しかスケールしない前提で設計する。

**層別の常駐コア配分表は置かない。** 制約はただ一つ:

> **call 内ピーク並列度 ≤ 32。** 具体的なバースト幅（guide-A* batch のスレッド数、slow field solve のスレッド数 = `EpisodeConfig.burst_threads`）は未計測の設計仮置きを固定せず、**PAR-1/PAR-2 ゲート（§6.2）の計測で per-map pin** する。

planner call 内のタイムライン（すべて framework の呼び出しスレッドが起点、区間ごとに fork → join）:

| 区間 | 実行形 | ケイデンス | 内容 |
|---|---|---|---|
| mid: demand/supply | fork-join バースト（≤32、PAR-2 で pin） | planner call 毎（min_comm 250–5000ms = 2.5–50 tick 相当、instance 依存） | 需要整形・flow 分解 guide 供給（guide-A* バースト）・K* コントローラ・pipeline KPI 計測 |
| fast: 実行核 | 単一スレッド（call スレッド） | planner call 内・反復 | 反復 causalPIBT 1-step + push bound + staged queue 組み立て |
| slow slice | fork-join（call 予算の固定 % slice、≤32） | ~100–500 tick 級（既定 ~100。slice は毎 call、計算本体は複数 slice に跨って再開可能） | 容量制約つき流計算 → 方向場 Φ 生成、region 別容量推定。back buffer に書き、epoch 境界で swap（§4.3） |
| telemetry flush | call スレッド上 | ウィンドウ境界 | [Knobs] バナー・counters/ledger 1 行 flush。**常駐 writer スレッドは持たない**。trace は決定的 size cap（`LORR_ROVNOU_TRACE_MAX_MB` + `truncated=1`、§2 T-5）で打ち切る — backpressure 依存の drop は非決定なので禁止 |
| exec | 単一スレッド、毎 tick、<1ms | 毎 tick | GO/STOP 裁定 + delay 推定のみ（thin、§3.3）。time-window 予約はここに**含まれない**（CONDITIONAL — §5.1 M6 entry 成立時のみ検討、§3.4） |

exec の毎 tick 経路は allocation-free / getenv-free / 再帰なし（§3.5）であり、executor 遅延 = all-STOP を構造的に回避する。fast（反復 PIBT）が「毎 tick」走ることは物理的にない — framework が planner を呼ぶのは min_comm 毎であり、毎 tick 呼ばれるのは exec だけである（§1.1）。

**guide-A* バースト（唯一の実証済み並列勝ち筋の移植）。** incumbent の `src/dp_fork/parallel_guide.h` は本リポジトリで唯一 e2e で勝った並列化（iron +55%、rand() レース修正 7dae5a3 後）。rovnou は同じ形を fork-join として持つ:

- **agent 単位のデータ並列**: 各 worker は自 agent の guide-A* だけを解く。書き込み先（agent の traj）は disjoint。
- **per-thread MemoryPool**: A* scratch はスレッド毎に一度確保して再利用。プール境界はキャッシュライン padding（incumbent 実測: padding なしで数百万回の false-sharing ping-pong）。
- **バッチ + 逐次 flow apply**: 全 fleet 一括バッチは全ルートが同じ stale flow snapshot を見て劣化する（iron 実測、= Jacobi 敗北と同型）。バッチ（default 128、iron 256、per-map pin）毎に**単一スレッドで** flow を apply して congestion 圧を更新してから次バッチへ。これが Gauss-Seidel 品質を保ったままバッチ内部だけ並列にする折衷。
- **per-cell seeded tie-breaker**: 共有 rand() は禁止（データレース事故の実測源）。タイブレークは cell 座標 + episode seed から導出する純関数。
- スレッド数上限 32・per-thread プールメモリ ~map.size() ノードで bound（incumbent `guide_par_threads()` と同じ理由）。

**スレッド運用規則:**
1. 並列実行区間は fork-join のみ — call 内で fork し、call 内で join する。**call の外で仕事をするスレッドはゼロ**。スレッド実体（プール）は episode 冒頭に frozen config から一度だけ生成してよい（hot path での thread create/destroy 禁止 — incumbent はバッチ毎 join のオーバーヘッドすら計測対象にしている）が、call 外ではタスクキュー空で待機するだけであり、call 外で状態を読み書きするタスクは存在しない。
2. 同時に走る fork-join 区間は 1 つ（ネスト・オーバーラップ禁止）。全区間合計の実行中スレッドは常に ≤ 32。
3. 借用・プリエンプションという概念は存在しない（常駐レイヤプールが無いため）。区間ごとに必要な幅を fork するだけ。
4. **ピン留めポリシー:** デフォルトは**論理分割のみ**で `sched_setaffinity` は使わない。コンテナ/共有 vCPU 環境では hard affinity が SMT 兄弟に踏まれてむしろ遅くなり得るため。affinity は config knob（default OFF）としてだけ用意し、eval 相当環境で paired A/B が勝った場合のみ per-map pin。

### 4.2 決定論 by construction

「決定論はテストで検出する」ではなく「非決定になり得る構造を書けなくする」。frozen-binary compare（同一入力 → byte 同一の行動列）を CI ゲートにする。

**SAFE パターン（このカタログ内のみ許可）:**

| パターン | 条件 | 用途 |
|---|---|---|
| data-parallel map（disjoint writes） | worker i の書き込み先集合が静的に排他（agent index で分割） | guide-A* バースト、per-agent 距離クエリ |
| 固定順 reduce | 部分結果を worker index 順に単一スレッドで畳む。浮動小数の和も順序固定 | flow の集計、Φ の正規化、KPI 集計 |
| double-buffered field | front/back の 2 面。back を書き切ってから epoch 境界で swap（§4.3 の generation counter） | Φ・容量マップ・oracle テーブル |
| バッチ間逐次 apply | 並列探索 → 単一スレッド apply の交互（上記バースト） | congestion 圧の Gauss-Seidel 更新 |

**BANNED パターン（実測事故に基づく墓標。コードレビューで無条件却下）:**

- **live state を変異させる background solve** — LORR_ASYNC の破滅（warehouse 939→0）。bg の solve_from が warm-carry を汚染した。rovnou では「fast/mid が読む状態を書けるのは fast/mid 自身の同期点のみ」を型で強制（slow は back buffer にしか書けない）。
- **逐次 Gauss-Seidel 品質が効く場所での batch-Jacobi** — Jacobi-FW は 4/4 seed で Gauss-Seidel に敗北（snapshot 凍結の情報損失）。「安全に並列化できるから」は品質を保つ理由にならない。flow/repair 系は必ずバッチ間逐次 apply 形にする。
- **共有 rand() / 共有 mutable RNG** — parallel guide の nondeterminism 事故。乱数が要る場所はすべて `hash(episode_seed, cell_or_agent_id, epoch)` の**ステートレス純関数**に置換。
- **hot path の getenv / 文字列処理** — −40% 級事故 2 件（A* ノード毎 / PIBT 呼び出し毎、iron_mini 実測 −42%）。`EpisodeConfig::resolve()` で episode 冒頭に一度だけ解決した frozen struct を参照。guard-test（内側ループのシンボルに getenv が到達しないことの静的チェック + 呼び出し回数カウンタ）を rovnou/tests に常設。

**Seed 規律:** episode seed を根とし、`seed_layer = hash(root, layer_id)`、`seed_unit = hash(seed_layer, unit_id, epoch)` の決定的導出のみ。スレッド ID・時刻・アドレスを seed に混ぜることを禁止（スレッド数を変えても結果が変わらないこと自体をテスト: T=1 と T=24 で byte-identical、これは incumbent の tests/parallel_guide_safety_test.cpp 系列の移植 — `rovnou.det.threads`）。

### 4.3 世代付き場（versioned field）— epoch 境界 swap

slow 層の場・容量は **double-buffer + 世代番号**で管理する。slow の計算は mid::plan 末尾の固定 % slice（call スレッド起点の fork-join）で走り、**back buffer にのみ**書く。公開は「全フィールドを書き切った後」の **epoch（= planner call 世代）境界での swap** 一回のみ:

```cpp
struct FieldSnapshot {           // SoA, 公開後 immutable
  uint64_t generation;           // 単調増加
  uint32_t built_from_epoch;     // どの観測窓（epoch）から作ったか（compass 監査用）
  std::vector<...> phi, cap, ...;
};
// front/back の 2 面。swap は epoch 境界（mid::plan 冒頭 or 末尾の同期点）で call スレッドが行う。
// 常駐スレッドが無いため atomic pointer は不要 — 世代番号は監査・compass 突合・replay のために持つ。
```

- **持続ルール**: mid/fast は front 世代を**その epoch の間ずっと**使う（epoch 途中で新世代に乗り換えない）。部分的に書かれた back buffer は原理的に見えない（swap 前は非公開）。これは two-condition law の「持続次元」を実装レベルで担保する仕掛けでもある — 場が tick 毎に揺れたら compass 検証が壊れる。
- **複数 slice に跨る計算**: 場の解計算が 1 slice に収まらない場合、back buffer + 反復カウンタを持ち越して次 call の slice で**再開**する（持ち越すのはデータであってスレッドではない）。完成するまで front（前世代）を使い続ける — planner timeout 時に staged queue を使い続ける framework 挙動と同型の劣化モード。間に合わなかった回数と `field_age`（§2 T-1）は KPI。
- 旧世代の解放は swap 時（2 面で足りる。汎用 GC は作らない）。

**10k-agent SoA のメモリ / false-sharing ノート:**
- agent 状態は AoS 禁止、フィールド毎の SoA（`pos[]`, `ori[]`, `phase[]`, ...）。10k agent × ~64B 相当 = per-field 数十 KB〜、fast 層のワーキングセットを L2 に収める。
- 書き込みが並列になる配列（バースト中の per-agent 結果）は agent index で分割されるので cell 粒度の false sharing は起きないが、**カウンタ類**（agent 毎の統計、worker 毎の busy_us）は per-thread 構造体に置き cache line align（incumbent の MemoryPool padding の一般化）。
- 3.4M cell（iron）の場: float32 1 面 = 13.6MB、int16 = 6.8MB。double buffer + 世代 2 面でも場 1 種あたり <60MB。cell フィールドは方向 4 成分でも SoA（`phi_n[], phi_e[], ...`）にして SIMD/prefetch を素直に効かせる。

### 4.4 GPU レーン（A10G 24GB、GPU インスタンスのみ — ゲート ID: GPU-A〜GPU-D）

**大原則: GPU は slow 層と preprocess 専用。per-tick / per-commit 経路には絶対に入れない。** planner 予算は 1s 級、executor は毎 tick 必着 — kernel launch (~10µs) は許容でも、転送・同期のジッタと「GPU が無い評価機がある」事実（CPU インスタンス = GPU なし）が per-tick 利用を構造的に禁止する。参考: 3.4M cell × float32 の場 1 面 = 13.6MB、PCIe ~12-25GB/s で片道 ~1ms — slow 層の ~100–500 tick 窓には無視できるが、per-tick に置くと予算の意味あるジッタ源になる。GPU 呼び出しは slow slice 内に閉じる: slice 内で非同期 launch → 次 call の slice 冒頭で completion poll（ホスト側スレッドは call 間で一切ブロック・常駐しない）。結果の公開は §4.3 の epoch 境界 swap のみ。

EV 順のオフロード候補（entry/kill の正準表は §6.2）:

**GPU-A: slow 層 flow/field 平衡計算 — batched sparse ops（EV 最高）**
- 内容: 容量制約つき流の反復（SpMV 型の圧力伝播）+ Bellman-Ford 緩和を 1M-3.4M cell グリッドグラフ上で回す。fixed-point 反復は GPU の得意形。
- メモリ: CSR で ~13.8M 有向辺（4 近傍）→ index int32 55MB + weight float32 55MB + 反復ベクトル数面 ~14MB/面。**合計 <300MB**、24GB に余裕。
- kernel 形状: cell 毎 1 thread の relaxation sweep（grid-stride loop）、または frontier ベース。方向 4 成分は SoA でそのまま coalesce。
- CPU fallback: 同一の反復を fork-join（burst_threads）の色分け（red-black）Gauss-Seidel で。**dual-build 必須**（CPU インスタンスは GPU なし）。
- entry: **slow 層 CPU 版が ~100–500 tick 級の窓に収まらないことが実測されて初めて起工**。kill 基準: eval 相当 GPU で「同一 residual 到達の wall-clock が CPU 実装の 3 倍未満の短縮」または「§4.5 parity ゲート不合格」または「slow 層の窓が CPU でも間に合っている（= 速くしても E[throughput] が動かない）」→ 殺す。**注意: 現時点で GPU 高速化が throughput に転化する証拠はない。slow 層が CPU 予算で窓に収まるなら本レーン全体が不要**であり、それが最初の 10 分判定。

**GPU-B: preprocess の全対 / tiered oracle 構築 — batched BFS wavefront**
- 内容: 30 分 offline preprocess 内で距離オラクルを焼く。orz の int16 三角全対 9.3GB は eval box 上で構築（LFS 積載しない — 実測方針どおり）。iron 3.4M cell は全対不可能なので tiered（landmark / region 境界からの多源 BFS）。
- メモリ: 多源 BFS を source バッチで: 3.4M cell × int16 × batch。batch 2048 で ~14GB — A10G に収まる最大級。結果は逐次 host へ書き戻し（pinned staging 経由、§4.5）。
- kernel 形状: level-synchronous frontier expansion、batch 次元でスレッドを埋める（1 cell × batch source を warp 単位で）。
- CPU fallback: incumbent 実証済みの data-parallel warm 構築（preproc 5.25x の移植）で 30 分内に収まることを先に確認 — **収まるなら GPU 版は書かない**。
- kill 基準: CPU 24 スレッドで 30 分予算に収まる最大テーブルと GPU のそれの差が、tiered oracle の精度段を 1 段も上げないなら殺す。

**GPU-C: batched multi-agent 距離クエリ — テーブル lookup（低 EV）**
- 内容: scheduler の割当候補評価で出る「k agent × m task の距離」を、GPU-B のテーブルをデバイス常駐にして一括 gather。
- メモリ: テーブル常駐分のみ（GPU-B と共有）。
- 現実: 10k × 数千の lookup は CPU でもメモリ帯域勝負で µs〜ms 級。**転送を往復させた時点でほぼ負ける**。mid 層（planner call cadence）に GPU を入れることは per-tick 禁止則のグレーゾーンでもある。entry/kill: CPU の同クエリが commit 予算の 10% を超えて初めて検討、それまで実装しない。

**GPU-D: NN ポリシー — 最後（証拠ゼロレーン）**
- 現在のエビデンス台帳に NN が効く測定は一つもない。pytorch イメージが許される事実は理由にならない。着手条件そのものをゲート化: 「compass 検証済みの教師信号 + オフライン再生で既存 slow 層を上回る」まで設計もしない。

### 4.5 障害モードと安全装置

- **GPU 不在 / driver・イメージ不整合**: 起動時に一度だけ `cudaGetDeviceCount` 相当で probe → 失敗なら CPU 経路へ**自動・無言**フォールバック（env 不要 — eval は env を積めない）。probe は preprocess/slow 初期化時のみ、hot path で再試行しない。
- **bit-parity ゲート（出荷条件）**: GPU 経路は「CPU 経路と同一出力」を CI で証明してからしか pin できない。整数系（BFS/oracle）は **bit 一致必須**。浮動小数の平衡計算は固定反復回数 + 固定 reduce 順で bit 一致を狙い、不可能な箇所のみ tolerance 受理 — ただしその場合、**下流の行動列が byte-identical であること**（Φ の量子化後一致）を最終ゲートにする。scores では検証しない（#1 RULE: verify logs, not scores）。
- **GPU 上の決定論**: `atomicAdd(float)` 禁止。reduce は固定順（segmented reduce / 決定的 tree）。cuSPARSE 等ライブラリの非決定 API を使う場合は決定的モードか自前 kernel。乱数は §4.2 と同じステートレス hash。
- **pinned memory 予算**: staging バッファは固定 ≤512MB を初期化時に一度確保（GPU-B の書き戻し二重バッファ含む）。episode 中の cudaMallocHost 禁止。ホスト RAM は 64GB インスタンスも存在するため、pinned + oracle テーブル + 場の合計に per-map 上限表を持つ。
- **タイムアウト**: GPU kernel がハングした場合に slow 層ごと死なないよう、§4.3 の「前世代を使い続ける」劣化モードがそのまま安全網になる。GPU 呼び出しは slow slice 内に閉じ、fast/mid からは front 世代経由でしか見えない。

### 4.6 ビルドシステム

- `rovnou/CMakeLists.txt` は **CUDA 任意検出**: `include(CheckLanguage); check_language(CUDA)` → 見つかれば `enable_language(CUDA)` + `ROVNOU_HAS_CUDA` を定義して `.cu` をビルド、無ければ **CPU only で完全ビルド**（nvcc 非依存が default。開発機 darwin でも全テストが回ることが条件）。GPU コードは `rovnou/gpu/` に隔離し、CPU 側は関数ポインタ/コンパイル時 dispatch で同一シグネチャの fallback を必ず持つ（dual-build 必須の実装形）。
- ランタイム選択は「ビルドに CUDA が入っている」×「probe 成功」の AND のみ。env 変数に依存しない（eval は env なし）。開発時の強制 CPU 経路用に `LORR_ROVNOU_GPU=off` だけ用意（default = auto、default-OFF 原則は rovnou 全体ゲート LORR_ROVNOU が担う）。
- **docker イメージ**: 推奨は `nvidia/cuda:12.6.3-devel-ubuntu22.04`。理由: (i) 本計画の GPU 用途は生 CUDA（SpMV/BFS/lookup）だけで torch ランタイムは不要、(ii) pytorch イメージ（2.5.1-cuda12.4）は数 GB 大きく、ビルド・転送・起動の全てで不利、(iii) cu124 と 12.6 の差異面を一つ消せる。pytorch イメージへ切り替えるのは GPU-D レーンの着手ゲートが開いた場合のみで、それまで選ばない。CPU インスタンス向けは同一ソースを素の gcc ビルドで通す（イメージ非依存であることが §4.5 フォールバックの前提）。
- CI マトリクス: {CPU-only build, CUDA build} × {T=1, T=24} × frozen-binary compare。GPU parity テストは GPU ランナーでのみ実行し、CPU-only 環境では自動 skip（fail ではなく）。

### 4.7 実装順序とゲート（本章分 — 正準表は §6.2）

1. **PAR-1（並列骨格）が先、GPU は最後。** fork-join 実行器 + 世代付き場（§4.3）+ seed 規律 + guard-test（getenv/rand 検出、T=1↔T=24 byte-identical）が rovnou 並列化の最初の deliverable。ここまで GPU コードは 1 行も書かない。
2. **PAR-2（guide-A* バーストの移植）**: incumbent パターンの写経 + rovnou 型システムへの適合。ゲート: arena 上で T=1 と byte-identical、wall-clock 短縮が計測できること。`burst_threads` / batch の per-map pin はここで測る。
3. slow 層 CPU 版が窓に**収まらない**ことが実測されて初めて GPU-A を起工。GPU-B は preprocess 予算実測後。GPU-C/GPU-D は §4.4 の entry 条件が満たされるまで凍結。

---

## §5 ゲート DAG・移行・テスト戦略

本節は rovnou の**昇格ゲート DAG・incumbent からの移行手順・テスト戦略**を規定する。日付・カレンダーは一切書かない（repo 規則）。全ゲートは「env-gate default-OFF + paired A/B + `[Knobs]` banner 契約 + verify_knobs 登録」の測定規律に従う（`feedback_verify_logs_not_scores` / `feedback_per_map_pin_not_global_default` を継承）。ゲート ID・entry/exit/kill の正準表は §6.2 統一ゲート表。

### 5.0 測定の宗教（全ゲート共通の前提契約）

- **default-OFF**: `LORR_ROVNOU` 未設定 = incumbent 経路がバイト同一。これは M0 の exit で機械的に証明し、以後の全コミットで CI ガードする。
- **凍結 config**: 全ノブは `core/episode_config.h` の `EpisodeConfig::resolve()` で episode 冒頭に一度だけ解決（正本は §1.4）。per-map pin 表は `static/map_signature.h` + adapters 側の表。ループ内 getenv/string 比較は guard-test（grep）で禁止（hot-path getenv 事故 2 件 = −40% 級の再発防止）。
- **`[Knobs]` expect 契約**: 各ゲートの A/B は、ON アームで期待される banner 行（例 `[Knobs] rovnou=on pibt=iter guide=flow_decomp kstar=off ...`）と **fires カウンタ > 0** を verify_knobs に事前登録してから走らせる。fire-but-no-gain（P1 winner-variant null の教訓）を「効いていない」と誤読しないため、fires と throughput を必ず別々に判定する。
- **paired A/B**: 同一シード・同一インスタンスの frozen-binary 比較。S=4 fast-bench（シードノイズ sd≈1.9%、`project_fast_bench`）でスクリーニング、8 シード paired（Wilcoxon）で確定。スコアの絶対値は信じない — ログのメカニズム指標と併読する。
- **判断は 10–20 分単位**（`feedback_iteration_speed`）。ゲート判定に >20 分の計測が要る場合は proxy を小さくする方が正しい。

### 5.1 マイルストーン / ゲート DAG

```
M0 telemetry+harness
 ├→ M1 fast-layer parity ──→ M2 supply scale-up ──→ M3 supply-coupled K*
 │        │                        │  (G-K 較正ゲートが M3 のもう一方の前提)
 │        │                        └→ (M2 kill 時: fast-layer port 縮退線)
 │        └→ M4 slow-layer field online ──→ M5 demand shaping
 │                                            └→ M6 (CONDITIONAL) window executor
 ├→ E2 exec semantics（M1 と並行可 — §3.6 の実体）
 └→ PAR-1 並列骨格 ──→ PAR-2 guide-A* バースト
                          └→ GPU-A/B/C/D（各 entry 実測が立った場合のみ、§4.4/§4.7）
```

依存の意味: M2 は M1 の parity 済み fast-layer 上でしか測れない。M3 は M2 の supply 解放 + §5.2 の between-K compass 較正ゲート（G-K）の**両方**が pass するまで online 化禁止。M4 は M1 のみに依存（M2/M3 と並行可）。M6 は全系の中で唯一「直接スループット EV なし」（executor 軸 ~0 の実測）なので条件付き最後尾であり、**entry 条件の正本は M6 の行**（§3.4 はここへの参照）。

#### M0 — テレメトリ + 計測ハーネス（rovnou の最初の成果物）

| 項目 | 内容 |
|---|---|
| entry | なし（起点） |
| 成果物 | `rovnou/adapters/`（framework フックからの dispatch、§5.3.1）、`[Knobs]` banner、fires/ledger カウンタ、`rovnou/tests/` CTest 名前空間 `rovnou.*`、golden-replay 基盤 |
| exit 指標 | §2 T-6 の 5 条件と統合: (a) **バイト同一 OFF 証明**: `LORR_ROVNOU` 未設定で incumbent 全 7 マップ smoke の出力（actions/events JSON）がアダプタ導入前バイナリと sha256 一致。(b) **golden replay green**: rovnou arena の決定論エピソード（固定シード×3）がチェックイン済み golden と一致。(c) guard grep + `verify_knobs.py --self-test` green。(d) mode=null エピソードで全カウンタ/ledger/compass 系列が出る。(e) 観測者効果ゲート p>0.1。 |
| kill 基準 | バイト同一が構造的に達成不能（framework 側 hook が副作用を持つ）→ dispatch 位置を Entry 層へ後退。観測者効果が消えない計測は機能ごと縮退（§2 T-6） |
| fallback | なし（ここが落ちたら計画全体が測定不能） |
| proxy / seeds / ticks | 全 7 マップ smoke: 600 tick × seed{0,1,2}。golden: arena 32x32 合成 grid × seed{0,7,13} × 300 tick |
| [Knobs] 契約 | OFF アーム: banner に `rovnou` 行が**出ない**こと自体を expect。ON smoke: `[Knobs] rovnou=on mode=shadow`（shadow = 計算するが incumbent 出力を返す。§2 T-6 条件 1 の計測のみ mode=null で行う — 役割分担は T-6 が正本） |

#### M1 — fast layer parity（反復版 causalPIBT）

| 項目 | 内容 |
|---|---|
| entry | M0 |
| 内容 | causalPIBT 1-step を**明示スタックの反復実装**で再実装（fleet 3600 での再帰 stack-overflow の構造的根絶、`project_causalpibt_recursion_stack_overflow`）。NMS 実測の常勝要素を最初から内蔵: 毎 call 再決定、work-counter bounded push（1000–3000 staged + planned agent への push skip）、安価な HM lookup。parking は台帳計上（park 数/park 滞留 tick を ledger に出す — room congealing の監視入口）。 |
| exit 指標 | 3 proxy マップの paired A/B で incumbent と **parity**（8 シード、差の 95%CI が ±2% 内 かつ p>0.1）。加えて衝突ゼロ・スワップゼロ・決定論（同シード 2 回実行バイト一致）。 |
| kill 基準 | いずれかの proxy で −5% 超が 8/8 → 反復化の実装バグとして差分デバッグ（kill ではなく blocking）。パリティ不能が 20 計測イテレーション続いたら設計見直し。 |
| fallback | **dev-only**: causalPIBT を rovnou 内に vendored コピー（dp_fork/default_planner へのシンボル依存を作らない形）した薄い wrapper で M2 以降を先行（parity 負債として記録）。**出荷不可** — ship 構成のリンク隔離テスト（§5.4.3、憲法第9条）は常時維持し、incumbent シンボルを adapter 越しに呼ぶ形は禁止（eval の pristine 上書き HARD RULE） |
| proxy / seeds / ticks | rand-proxy（random 中型 / fleet 600）、maze-proxy（maze333 級）、room-proxy（room 中型 / cap 100 pin 込み）。スクリーニング S=4×600t、確定 8 シード×1800t |
| [Knobs] 契約 | `[Knobs] rovnou=on pibt=iter push_bound=<n>`、expect: `pibt_iter_depth_max` fires>0 かつ `pibt_recursion` カウンタ=0（再帰経路が存在しないことの実行時証明） |

#### E2 — 実行意味論 + delay 安全性（§3.6 の実体）

| 項目 | 内容 |
|---|---|
| entry | M0（M1 と並行可） |
| 内容 | §3 の実行意味論（3–10 tick 物理・staged 契約・GO/STOP 裁定・delay 推定器）の安全性検証。property テスト + 敵対的 delay 注入 + 決定論的 delay-replay + fuzz + hot-path guard（§3.6.1–3.6.3） |
| exit 指標 | §3.6 全 green + arena 上で delay ありの paired 比較（3-tick 物理 vs unit-speed 近似）が回帰なし |
| kill 基準 | 敵対的注入下で不変量違反が設計修正 2 回で消えない → §3.3 arbiter を「全競合 STOP」の保守版へ退避して先へ進む |
| proxy / seeds / ticks | arena 合成 grid、p×dur 全格子 fuzz（§3.6.3）、500 tick 数千本 |
| [Knobs] 契約 | `[Knobs] rovnou=on exec=thin`、expect: `stop_reasons` 4 分計出力、`go_rate` 出力、sanity: 計画済み W 比率 ≈99.5% オーダー再現 |

#### PAR-1 / PAR-2 — 並列骨格と guide-A* バースト（§4.7 の実体）

| 項目 | PAR-1 | PAR-2 |
|---|---|---|
| entry | M0 | PAR-1 |
| 内容 | fork-join 実行器 + 世代付き場（§4.3）+ seed 規律 + guard-test（getenv/rand 検出） | incumbent parallel_guide.h パターンの fork-join 移植（per-thread MemoryPool / バッチ+逐次 apply / per-cell tie-breaker） |
| exit 指標 | T=1↔T=24 byte-identical（`rovnou.det.threads`）。GPU コードはここまで 0 行 | arena 上で T=1 と byte-identical + wall-clock 短縮の実測。`burst_threads`/batch を per-map pin |
| kill 基準 | —（骨格） | 短縮なし → 単スレ維持 |
| 備考 | ゲート名に PAR- 接頭辞を使うのは、incumbent lane の NMS port（P1 dynamic priority cap / P2 push bound）との ID 衝突を避けるため | 同左 |

#### M2 — supply scale-up（flow 分解 guide 供給）**← 本設計の主賭け金**

| 項目 | 内容 |
|---|---|
| entry | M1 |
| 内容 | guide-path 供給を flow 分解（容量制約つき多品種流 → 経路束の decomposition）で生成し、per-agent A* 供給の崩壊点を撤去する。**根拠**: orz K 1200→1800 の動的引き上げは NULL（+0.57% p=1.0）— K 単独では効かない。supply_processed/supply_required が 55%→8% に崩壊するのが機構で、K* は読み出しに過ぎない（supply が binding constraint）。FW の**二重義務**（pricing + 唯一の fleet-wide 軌道修復 ~400 agents/cycle、殺すと −24.8%）を引き継ぐこと: 置換系は deviation-trigger の event-driven 再分解で修復義務を担い、**修復スループット ≥ incumbent** をサブゲート M2-R に持つ。 |
| exit 指標 | **orz-proxy_3600 で N=2500 時に supply_processed/supply_required ≥ 90%**（incumbent は同条件 8–55%）。サブゲート M2-R: repair 件数/cycle ≥ 400 相当、rand-proxy で throughput 非退行（FW 置換の副作用検出）。 |
| kill 基準 | supply_processed/supply_required が N=2500 で 60% を超えられない（3 設計イテレーション後）→ **設計全体の EV が fast-layer port（M1 の反復 PIBT + push-bound + parking 台帳）に縮退**。M3 は自動 kill。これを台帳に正直に書く。 |
| fallback | incumbent FW を供給源として残し、rovnou は分解のみ担う混成モード（pricing=FW, decomposition=rovnou） |
| proxy / seeds / ticks | orz-proxy_3600（orz900d 縮約、fleet 3600 まで振れる）を主戦場。K∈{1200,1800,2500}の 3 点 × 8 シード × 1800t。修復サブゲートは rand-proxy 8 シード × 1800t |
| [Knobs] 契約 | `[Knobs] rovnou=on guide=flow_decomp repair=event`、expect: `supply_processed`/`supply_required` 両カウンタ出力（比率をログから直接計算）、`repair_fires`>0、`repair_agents_per_cycle` 分布出力 |

#### M3 — supply-coupled K* コントローラ

| 項目 | 内容 |
|---|---|
| entry | M2 pass **かつ** §5.2 の G-K 較正ゲート pass |
| 内容 | admit を supply_processed/supply_required で gate する supply 結合型 K* 制御。**admit-slow / evict-fast の非対称**を型として持つ（供給悪化時は即時退避、回復時は緩やかに入場）。evict された agent は room 教訓（parked robots = walls、congealing 51.5→66.6% → plan idle 74.2%）に従い低トラフィック cell へ depot-drift（§1.2 `mid/kstar_controller.h`）。 |
| exit 指標 | supply 解放後の K カーブ（K∈{1200,1800,2500,3600}）が **正の傾き**（completions が K に対し単調増、最上点が現行 pin 1200 を 8 シード paired で有意に上回る）。 |
| kill 基準 | supply ≥90% でも K カーブがフラット → **K* 賭け金全体を park**（K 上げの EV は存在しない、physics ceiling 側の仮説が勝ち）。コントローラは admission 安全弁としてのみ残す。 |
| fallback | 静的 per-map cap pin（incumbent 方式）に戻す。cap 値だけ M2 の supply 改善下で再サーベイ |
| proxy / seeds / ticks | orz-proxy_3600、K 4 点 × 8 シード × 3000t（K カーブは長尺でないと平衡が読めない — 0.31/tick 平衡の教訓） |
| [Knobs] 契約 | `[Knobs] rovnou=on kstar=coupled admit_gate=supply`、expect: `supply_admitted`/`supply_evicted` 双方>0、`kstar_k_current` の時系列ログ、evict→depot の `park_drift_fires`>0 |

#### M4 — slow layer field online（~100–500 tick 周期の持続方向場 Φ）

| 項目 | 内容 |
|---|---|
| entry | M1（M2/M3 と並行可） |
| 内容 | realized completions を compass とする持続方向場（within-run compass は corr 0.91–0.97 で妥当性済み — ただし**同一 K 内**のみ。ポテンシャル項は両役割で死亡確定、λ=0 のみ）。**open-map fallback を事前登録**: 回廊抽象は orz/bos/rand（EV の在処）で退化する実測があるため、open マップは「region partition + realized completions からの経験的地域容量」を場の入力にする形を、計測開始前に書面で固定する（後出しの形替え禁止）。 |
| exit 指標 | ≥2 マップで paired win（8 シード、p<0.05、+1.5% 以上）。うち 1 つは open マップ（rand または orz-proxy）であること — 回廊マップだけの勝ちは exit と認めない。 |
| kill 基準 | open マップ全滅（回廊のみ勝ち）→ 場は静的 CMA（既 ship +3.67%）の増し掛けに縮退、動的 slow-layer は park |
| fallback | 静的 `.w` フィールド（428957f 系）を EpisodeConfig の初期値として維持 |
| proxy / seeds / ticks | rand-proxy + orz-proxy_3600 + room-proxy の 3 面。S=4×600t スクリーニング → 8 シード×3000t 確定（場は持続次元なので長尺必須） |
| [Knobs] 契約 | `[Knobs] rovnou=on field=online fallback=region_cap`、expect: `field_update_fires`>0（~100tick 周期で発火数が tick 数/周期に一致）、open マップでは `region_partition_cells` 出力 |

#### M5 — demand shaping（地域 quota × 容量余裕の scheduler）

| 項目 | 内容 |
|---|---|
| entry | M4（場の地域容量推定を入力に使う）+ M2（供給が絞られたままだと需要整形の効果が測れない） |
| 内容 | task 選択を地域容量余裕で shaping。**pipeline 契約を明示 KPI 化**: errand look-through の墓標（agent-time を解放しても commit/staging パイプラインに再吸収され e2e NULL）を踏まえ、正準 4 KPI（commit_cadence_ticks / staged_depth_p50 / admission_per_tick / empty_queue_ticks）を計測 KPI として同時にスケールさせる。 |
| exit 指標 | ≥2 マップ paired win + `empty_queue_ticks` 率の有意減（maze 10.4% 基準）。pipeline 4 KPI が非退行。 |
| kill 基準 | throughput NULL かつ pipeline KPI 改善なし → scheduler 軸は fulfill 実測（axis closed）どおり park |
| fallback | incumbent default scheduler（fulfill-B 崩壊の教訓: stock scheduler bypass は危険） |
| proxy / seeds / ticks | fulfill-proxy + maze-proxy + orz-proxy_3600、8 シード×1800t |
| [Knobs] 契約 | `[Knobs] rovnou=on demand=quota`、expect: `quota_fires`>0、`empty_queue_ticks` / `commit_cadence_ticks` / `staged_depth_p50` / `admission_per_tick` の台帳出力 |

#### M6 — （CONDITIONAL）time-window 予約 executor 層

| 項目 | 内容 |
|---|---|
| entry（**本計画で唯一の正規トリガ — §1.1/§3.4 はここへの参照**） | M1–M5 の主要ゲート決着後、**かつ**次の 2 トリガが**両方**成立した場合のみ着手可: (1) fast 層が **2 コミット窓以上**にまたがる staged 深さを恒常的に emit している（`staged_depth_p50 ≥ 2 × steps_min` が box 実測で確認できる — 窓を「予約」する意味が生じる最小条件）。(2) §3.3 arbiter の `stop_reasons{order}` により go_rate < 85% が per-map pin 後も残るマップが存在する（rand 相当の STOP 増幅の残存）。 |
| 内容・正当化 | executor 軸はスループット上振れ ~0 が全マップ実測（[BTPGSCAN]: STOP の 99.5% は planner 計画済み W）。正当化は**簡素化 + 高 K 安全性のみ**で、直接 EV を主張しない。唯一の例外候補は rand（10x STOP 増幅、go_rate 75%）。MVP 設計は §3.4。 |
| exit 指標 | rand-proxy で paired 非退行 + go_rate 改善 ≥5pt、他マップ非退行。コード簡素化（削減行数/モジュール数）を副次成果として記録。 |
| kill 基準 | rand で go_rate 改善が throughput に変換されない（P1 の fire-but-no-gain と同型）→ 即 seal、以後この軸を再訪しない |
| fallback | M1 の per-call 再決定のまま（window 層なし） |
| proxy / seeds / ticks | rand-proxy を delay プロファイル 3 種（p=0.0005/0.005/0.02 × duration uniform/gaussian）で、8 シード×1800t |
| [Knobs] 契約 | `[Knobs] rovnou=on window=on`、expect: `window_reserve_fires`>0、`go_rate` per-tick 台帳 |

### 5.2 Between-K compass 較正ゲート（G-K — M3 の前提条件）

**動機**: completions-only compass は within-run（同一 K 内）でのみ妥当性済み（corr 0.91–0.97）。**K を跨いだ判別力は未検証**であり、未検証 compass で admission を駆動するのは two-condition law 違反（AE-1 null の再演）。よって K* コントローラの online 化前に専用較正ゲートを置く。**本節が較正ゲートの登録簿（正本）**であり、§2 T-3 の注意書きはここへの参照である。

- **手順（offline、コントローラ不在で実施）**:
  1. orz-proxy_3600 と rand-proxy で K∈{600,1200,1800,2500,3600}（rand は {200,400,600,700}）の静的 K-sweep、各点 8 シード × 3000t。
  2. 各隣接 K ペアで「compass が予測する限界完了率の符号」（短窓 completions/tick の差）と「実現 Δthroughput の符号」（3000t 総完了の paired 差）を突合。
  3. **pass**: 符号一致率 ≥ 80% かつ Spearman ρ ≥ 0.6（sweep 点横断）。
  4. **kill**: ρ < 0.4（selection ceiling と同じ閾値 — corr<0.40 は「判別不能」の実測基準）→ K* は compass なしで駆動できないため M3 全体を park。supply gate（supply_processed/supply_required）単独の安全弁 admission のみ残す。
- **登録**: 較正の判定式・閾値・sweep 点は計測開始前に本ファイルに固定（この節が登録簿）。後から閾値を動かす場合は新ゲートとして別名で追加する。
- **[Knobs] 契約**: sweep 各アームは `[Knobs] rovnou=on kstar=off k_pin=<K>` を expect（コントローラが混入していないことの銘板）。

### 5.3 統合・移行（adapter / pin 移送 / 提出戦略）

#### 5.3.1 アダプタ設計（統一形 — §1.2/§1.3 と同一の形状）

- **framework 側フックは 2 ファイルのみ**: `src/MAPFPlanner.cpp` と `src/TaskScheduler.cpp` に `LORR_ROVNOU` 分岐（現行の `#include "dp_fork/map_config.h"` dispatch と同型、`src/TaskScheduler.cpp:30` 参照）。**毎 tick の executor 入口**は framework が毎 tick 発行する per-tick action 要求（MAPFPlanner 経由の Entry 呼び出し）を使う: rovnou はこの per-tick 呼び出しを `executor_bridge → exec::arbitrate` にのみ流し、mid/fast の再計画は min_comm 境界の planner call でのみ走らせる（§1.1 の層対応）。
- **rovnou 側のリンク TU は `adapters/rovnou_entry.cpp` の 1 個**（§1.3）。planner_bridge / scheduler_bridge / executor_bridge の 3 枚はその内部構造であり、main build に露出するのは rovnou_entry のみ。
- framework ファイル（CompetitionSystem/Simulator/TaskManager/SharedEnv/Tasks）は不可触、`default_planner/*` は eval で pristine 上書きされるため **rovnou から dp_fork シンボル・default_planner シンボルへの依存ゼロ**をリンクテストで担保（`feedback_default_planner_overwrite` の HARD RULE）。
- per-map pin 表は `static/map_signature.h`（マップ署名 → frozen pin 値）+ adapters 側の表で、`EpisodeConfig::resolve()` が焼き込む。eval は env を一切設定しないので、**ship = この表の値**であり env は A/B 専用オーバーライド。
- adapter は SharedEnv の読み取りと action 書き出しのみ。rovnou/core は stdlib-only 純粋ヘッダを維持（`docs/CONSTITUTION.md` 憲法第9条）。

#### 5.3.2 pin 移送リスト（incumbent → per-map pin 表）

各 pin は「**移送**」（実測済み・機構が rovnou でも同一 → EpisodeConfig の field 初期値として持ち込む）か「**再ゲート**」（機構が変わるため再測定するまで OFF）のどちらかに明示分類する:

| incumbent pin | 値/出典 | 扱い |
|---|---|---|
| per-map cap（iron 6000 / fulfill 6000 / room 100 / orz 1200） | density caps shipped / G2 curve / K-null | **移送**（M3 が pass するまで静的 pin のまま） |
| lanes（maze penalty=10、warehouse/fulfill penalty=100、orz/bos は**張らない**） | lanes audit / fulfill saturation | **移送**（値ごと。orz/bos lanes WRONG も pin として明記） |
| guide_p=8（against-flow） | map_config.h dose-response | **移送** |
| guide_par BATCH256（iron） | iron profile +55% | **再ゲート**（rovnou の供給系は flow_decomp で別物。PAR-2 で pin し直す） |
| fulfill cap_fraction / crisscross | fulfill 系実測 | **移送** |
| rand: phi pin + 静的 CMA field `.w`（428957f） | GGO-G1 +3.67% | **移送**（M4 の online 場はこの上への増し掛けとして測る） |
| fw per-map on/off（rand NEEDS、fulfill wins without） | map_config.h `bool fw` | **再ゲート**（M2 が FW の義務を引き継ぐため、混成モードの間のみ移送値を使用） |
| dyn_fleet rotation（a043b50、room 系） | room ratchet cure | **再ゲート**（M3 の depot-drift と重複するため統合先で再測） |
| dist oracle 階層（orz 9.3GB int16 全対は eval 箱 30 分 preprocess で構築、LFS には載せない; iron 3.4M cells は全対不可 → tiered） | allpairs/dist_oracle 実測 | **移送**（oracle 層はそのまま流用可能な数少ない資産） |

#### 5.3.3 提出戦略（スコアは incumbent を絶対に下回らない）

1. rovnou は incumbent と**同居**して default-OFF のまま提出物に入る（バイト同一 OFF 証明が M0 で済んでいる限りリスクゼロ）。
2. あるマップの該当ゲートが**全て** pass → そのマップだけ per-map pin 表の pin を flip（per-map flip、`feedback_per_map_pin_not_global_default`）。
3. flip は必ず**提出ゲート**を通す: box 実測 → 実提出 → 隠し eval で非退行確認（eval-reversal 税対策 — local +48% が t1800 で反転した前例）。マイルストーン毎に少なくとも 1 回の実提出でドリフトを検出。
4. Python runtime チェックボックスは UNCHECK（score=0 事故防止）。LFS 10GB 予算内、orz 全対は載せない。

### 5.4 テスト戦略（t-wada TDD、既存スイートから隔離）

#### 5.4.1 構成

- `rovnou/tests/` が唯一のテスト置き場。CTest 名前空間は**ドット区切り** `rovnou.*`（`rovnou.unit.*` / `rovnou.det.*` / `rovnou.golden.*` / `rovnou.diff.*`）で既存 `tests/` と完全分離（`ctest -R '^rovnou\.'` で単独実行）。ビルドも rovnou サブプロジェクト（`make -C rovnou test` / 独自 CMakeLists、§1.3）。
- **RED → GREEN → REFACTOR を厳守**: 各モジュール（types/grid/oracle/pibt/window/flow/field/demand/kstar）は、失敗するテストを先に書いてから実装する。**「テレメトリ + テストのないモジュールは merge しない」**を PR チェックリストの機械条項にする（ledger カウンタの出力テストを含む）。

#### 5.4.2 テスト種別（ピラミッド比率 目安 60 : 25 : 10 : 5）

| 層 | 内容 | 比率 |
|---|---|---|
| unit（60%） | 純粋 seam ごと: iterative-PIBT の優先度継承 1 ケース単位、flow 分解の保存則、EpisodeConfig::resolve の一回性、oracle の対称性/三角不等式 | 最多・ms 級 |
| property（25%） | arena 上の delay fuzz（p∈[0.0005,0.02]×duration[1,200] をランダム注入）で**不変量**: 衝突ゼロ・スワップゼロ・全 agent 前進性・多 tick アクション原子性（開始後は STOP のみ許容）— §3.6.1 と同一の不変量セット | シードスイープ |
| golden replay（10%） | 決定論エピソード（固定シード）の action 列をチェックイン。差分が出たら「意図した変更か」を必ず人間が判定してから golden 更新 | 決定論の番人 |
| differential（5%） | 同一エピソード入力（同 grid/tasks/delay 列）で rovnou vs incumbent を並走させ、完了数・安全性・per-tick 時間を突合。M1 parity ゲートの実体 | 遅い・少数 |

#### 5.4.3 perf floor と構造ガード

- **perf floor テスト**: per-tick 実行経路（exec 一式）と call 内経路（fast 一式）を 10k agents 合成 grid で ≤ X µs/tick（X は M1 で incumbent 実測から凍結し、テストに定数として焼く）。**allocation-free 断言**: カスタムアロケータのカウンタで「tick ループ内 heap 割当 = 0」を assert（planner 初期化後）。
- **frozen-config guard grep**: `getenv|std::stoi\(.*env|string 比較` が `rovnou/core/` `rovnou/adapters/`（`EpisodeConfig::resolve` 実装点を除く）に現れたら FAIL するスクリプトテスト（incumbent の runtime_tuning_guard_test.sh と同型を rovnou 名前空間に複製）。
- **再帰禁止 grep + 実行時カウンタ**: pibt 実装ファイルに自己再帰呼び出しが無いことの静的 grep + `pibt_recursion==0` の実行時 assert（M1 [Knobs] 契約と同一カウンタ）。
- **リンク隔離テスト**: rovnou 単体 .o 群を dp_fork/default_planner シンボル無しでリンクできることを CI で確認（eval の pristine 上書き事故の構造的防止。M1 の dev-only vendored fallback 使用中も ship 構成では常時 green を維持）。
- **バイト同一 OFF テスト**: M0 exit の証明を常設 CI 化（OFF アーム smoke の出力ハッシュ比較、`rovnou.off_identity`）。

### 5.5 リスク台帳（top 8）

| # | リスク | 検出シグナル | 緩和 |
|---|---|---|---|
| 1 | **M2 supply scale-up 失敗**（本計画の主賭け金が外れる） | supply_processed/supply_required が N=2500 で 60% を超えない（3 設計イテレーション） | 正直な縮退線を事前宣言: 設計 EV は fast-layer port（M1）+ pin 再サーベイに縮退。M3 自動 kill。混成モード（FW pricing + rovnou 分解）を中間避難所に |
| 2 | **between-K compass 無効**（G-K fail） | 符号一致 <80% / ρ<0.4 | K* を park、supply gate 単独の安全弁 admission のみ。AE-1 の教訓どおり「より良い oracle で再挑戦」はしない |
| 3 | **回廊抽象が open マップで退化**（EV の在処で場が組めない） | region partition の容量推定が completions と無相関 / QUEUE 爆発（lattice 137k→418k の再演） | open-map fallback（region + 経験容量）を M4 で**事前登録**、回廊系の勝ちだけでは exit 不可の条項 |
| 4 | **eval-reversal 税**（box 勝ち→隠し eval 負け） | 提出スコアと box paired 結果の乖離 | 全マイルストーンに提出ゲート、per-map flip のみ、incumbent 同居 default-OFF でスコア下限を保証 |
| 5 | **PIBT depth/仕事量爆発 at scale**（3600+ fleet） | ASan/perf floor テスト赤、park 率の異常上昇 | 反復実装 + work-counter bound を M1 の exit に内蔵、`pibt_recursion==0` 実行時 assert、park 台帳で「静かな劣化」を可視化 |
| 6 | **GPU 不在インスタンス**（64GB CPU 箱に配られる） | eval 環境識別ログ | rovnou core は CPU-only 前提で設計、GPU は slow/preprocess の任意加速のみ（GPU-A/B、dist_oracle の CPU-twin 前例踏襲）。128GB 前提の全対 oracle は 64GB fallback tier を pin 表に持つ |
| 7 | **framework 更新でアダプタ乖離**（startkit upgrade で hook 面が変わる） | M0 バイト同一 CI が赤くなる / upgrade_start_kit.sh 後の differential 赤 | adapter 面をフック 2 ファイル + リンク TU 1 個に限定、framework 型への依存を SharedEnv 読取に限定、upgrade 直後に M0 証明を再実行する手順を Makefile 化 |
| 8 | **二セッション repo 競合**（incumbent lane と rovnou lane の並行開発） | 相互 rebase 事故、`[Knobs]` banner の不整合、golden の意図せぬ更新 | git worktree 分離（rovnou 作業は専用 worktree/branch）、rovnou は `rovnou/` + フック 2 ファイル以外に触れない freeze 規律、golden 更新は PR レビュー必須 |

### 5.6 工数シェイプと incumbent レーン

日付は書かない。相対サイズ（S/M/L）のみ:

| ゲート | サイズ | 備考 |
|---|---|---|
| M0 | S | 大半は既存の測定規律の移植（banner/verify_knobs/golden 雛形） |
| M1 | M | 反復 PIBT 本体 + differential ハーネス。arena が既に土台 |
| E2 | M | property/fuzz/敵対的注入。arena 拡張が本体 |
| PAR-1 | S | fork-join 骨格 + 決定論テスト |
| PAR-2 | S | incumbent パターンの写経 + pin 計測 |
| M2 | **L** | 主賭け金。flow 分解 + 修復義務引き継ぎ + orz-proxy_3600 整備 |
| G-K | S | offline sweep のみ（コード追加ほぼなし、計測が本体） |
| M3 | S | M2/G-K pass 後なら controller 自体は小さい（非対称 admit/evict + drift） |
| M4 | L | online 場 + open-map fallback の二本立て |
| M5 | M | scheduler shaping + pipeline KPI 配線 |
| M6 | M（条件付き） | entry 条件（M6 行）が満たされない限りゼロ |
| GPU-A〜D | 条件付き | 各 entry 実測が立つまでゼロ（§4.4/§4.7） |

**incumbent レーンは止めない**: rovnou は測定を止める口実ではない。並行して P1（dynamic priority cap α≈0.4–0.5）/ P2（work-counter push bound の incumbent 側 port）等の NMS port は incumbent lane で出荷・計測を継続する。incumbent 側で得た pin・法則（例: room congealing の de-congealing 系）はその都度 §5.3.2 の移送表に追記し、rovnou のゲート設計へ反映する。両レーンの成果はどちらが勝っても per-map pin として合流する — 提出物のスコア単調性（incumbent を下回らない）が両レーン共通の不変量である。

---

## §6 付録

### 6.1 統一ノブ表（正準 — 全節・全ゲートはこの表の ID/名称を使う）

| knob / pin | 種別 | default | 層 / owner | 備考 |
|---|---|---|---|---|
| LORR_ROVNOU | env gate (dev) | OFF | adapters/rovnou_entry | マスターゲート。ship は env でなく per-map pin（static/map_signature.h → EpisodeConfig）。banner: `rovnou=on\|off`。OFF = incumbent バイト同一 |
| LORR_ROVNOU_MODE | env value (dev) | live | adapters | `null`(全員W、M0 / §2 T-6 条件1) / `shadow`(計算するが incumbent 出力、M0 smoke) / `live` |
| LORR_ROVNOU_SLOW / _MID / _FAST / _EXEC | env gate (dev) | OFF | 各層 | 旧 `_SCHED` は `_MID` に改名（sched は mid 配下 subsystem）。各 opt-in、banner に onoff。verify_knobs KNOB_MAP 登録必須 |
| LORR_ROVNOU_WINDOW | env gate (dev) | OFF | exec/window_reserve | M6 CONDITIONAL 層。pin 名: `enable_window_layer=false`（rand のみ検討対象） |
| LORR_ROVNOU_GPU | env value (dev only) | auto | slow/static バックエンド | auto = CUDA build AND probe 成功。eval は未設定（無言 CPU フォールバック）。banner 検証対象外 |
| LORR_ROVNOU_TRACE_AGENTS | env value | unset | telemetry | csv\|auto\|all。bench パススルーのみ（banner 検証対象外、LORR_CONG_W 前例踏襲） |
| LORR_ROVNOU_TRACE_TICKS | env value | unset | telemetry | start:end |
| LORR_ROVNOU_TRACE_OUT | env value | unset | telemetry | trace sink パス |
| LORR_ROVNOU_TRACE_MAX_MB | env value | 1024 | telemetry | 決定的打ち切り + `truncated=1` 記録（backpressure drop は禁止） |
| LORR_ROVNOU_RECORD | env value | unset | telemetry/replay | episode 入出力 capture パス |
| ROVNOU_TELEM_LEVEL | compile-time | 1 | telemetry | 0=counters / 1=+ledger / 2=+trace。レベル外 emit は if constexpr で消滅 |
| kstar_init | per-map pin | map 依存（orz 1200 等、§5.3.2 移送表） | mid/kstar_controller | dev のみ env override 可 |
| push_bound | per-map pin | 1000–3000 | fast/push_bound | NMS work-counter 移植 |
| staged_depth_max | per-map pin | steps_commit 以上（§3.1.2 式で導出） | mid/commit_pipeline | |
| admit_step_max / evict_trigger | per-map pin | M3 で pin | mid/kstar_controller | admit-slow / evict-fast 非対称を壊す変更は禁止 |
| enable_window_layer | per-map pin | false | exec | M6 pass 後 rand のみ flip 候補 |
| use_open_map_partition | per-map pin | static preprocess が決定・焼き込み | static | corridor 抽象 or open fallback |
| burst_threads | per-map pin | ≤32（PAR-2 で pin） | mid/guide_supply, slow | call 内ピーク並列度 ≤32 制約下のバースト幅（§4.1） |
| lanes / caps / guide_p / 静的 .w / fulfill cap_fraction | per-map pin | §5.3.2 移送表の値 | 各層 | 「移送」/「再ゲート」の分類どおり。orz/bos lanes は張らない pin も明記 |
| （廃止）LORR_ROVNOU_TRACE 単一 bool | — | — | — | EpisodeConfig.trace_on を TraceConfig 構造体に置換（§1.4） |

### 6.2 統一ゲート表（正準 — stage/gate ID の正本）

| gate ID | 旧表記（節内の呼称 → 本書の定義箇所） | entry | exit（要約） | kill（要約） |
|---|---|---|---|---|
| M0 telemetry+harness | telemetry「Milestone 0」/ T-6、gates M0 → §2 T-6 / §5.1 M0 | なし（起点） | T-6 の 5 条件と M0 exit を統合: OFF バイト同一（7map smoke, sha256）、golden replay 一致、guard grep + verify_knobs self-test、観測者効果 p>0.1 | バイト同一が構造的に不能 → dispatch 位置後退 / 観測者効果が消えない計測は縮退 |
| M1 fast parity | gates M1 → §5.1 M1 | M0 | 3 proxy paired parity（±2% CI, p>0.1）+ 衝突ゼロ + 決定論 + `pibt_recursion==0` | parity 不能 20 計測イテレーション → 設計見直し（fallback は dev-only vendored copy に限定） |
| E2 exec semantics | exec-delay 旧「増分 2」§6.4 → §3.6.4 / §5.1 E2 | M0（M1 と並行可） | §3.6.1–3.6.3 全 green + 敵対的 delay 注入で不変量維持 + arena paired 非回帰 | 設計修正 2 回で不変量違反が残る → 全競合 STOP の保守 arbiter へ退避 |
| PAR-1 並列骨格 | parallel-gpu 実装順序 1（旧「増分 3」前提）→ §4.7 / §5.1 | M0 | fork-join 骨格 + snapshot 世代 + seed 規律 + T=1↔T=24 byte-identical | —（骨格。GPU コードはここまで 0 行） |
| PAR-2 guide-A* バースト | parallel-gpu 実装順序 2 → §4.7 / §5.1 | PAR-1 | T=1 と byte-identical + wall-clock 短縮の実測 | 短縮なし → 単スレ維持（注: 「P1/P2」は incumbent lane NMS port 名と衝突するため PAR- 接頭辞） |
| M2 supply scale-up | gates M2 → §5.1 M2 | M1 | orz-proxy_3600 N=2500 で supply_processed/supply_required ≥90% + サブゲート M2-R（repair ≥ incumbent FW 400/cycle 相当、rand-proxy 非退行） | 3 設計イテレーションで 60% 未達 → fast-layer port へ縮退、M3 自動 kill（混成 FW pricing + rovnou 分解が避難所） |
| G-K between-K compass | gates §2 → §5.2（§2 T-3 注意書きの正本） | M1（offline K-sweep、コントローラ不在） | 符号一致 ≥80% かつ Spearman ρ≥0.6 | ρ<0.4 → M3 park、supply gate 単独の安全弁 admission のみ |
| M3 supply-coupled K* | gates M3 → §5.1 M3 | M2 AND G-K | K カーブ正傾き、最上点が pin 1200 を 8 シード paired で有意超過 | supply≥90% でも K カーブ flat → K* 賭け金 park |
| M4 slow field online | gates M4 → §5.1 M4 | M1（M2/M3 と並行可） | ≥2 map paired win（うち open map 1 以上、+1.5%、p<0.05）。open-map fallback は事前登録 | open 全滅 → 静的 CMA 増し掛けへ縮退 |
| M5 demand shaping | gates M5 → §5.1 M5 | M4 AND M2 | ≥2 map win + empty_queue_ticks 有意減 + pipeline 4 KPI 非退行 | throughput NULL かつ KPI 改善なし → scheduler 軸 park |
| M6 window layer (CONDITIONAL) | gates M6 = exec-delay §4 → 正本は §5.1 M6 行に一本化（§3.4 は参照） | M1–M5 決着 AND 2 トリガ（staged_depth_p50 ≥ 2×steps_min 恒常、pin 後も order-stop go_rate<85% の map 残存） | rand-proxy 非退行 + go_rate ≥5pt 改善 + 他 map 非退行 | go_rate 改善が throughput に変換されず → 即 seal、再訪しない |
| GPU-A slow field solve | parallel-gpu §4(a) → §4.4 | slow CPU 版が ~100–500 tick 級窓に収まらない実測 | §4.5 parity（Φ 量子化後に行動列 byte 同一） | CPU 比 3 倍未満短縮 / parity 不合格 / CPU で窓に収まる → 殺す |
| GPU-B preprocess oracle | parallel-gpu §4(b) → §4.4 | CPU 24T が 30 分予算に収まらない実測 | bit 一致 parity | 精度 tier が 1 段も上がらない → 殺す |
| GPU-C batched query | parallel-gpu §4(c) → §4.4 | CPU クエリが commit 予算の 10% 超 | 同上 | それまで実装しない（凍結） |
| GPU-D NN ポリシー | parallel-gpu §4(d) → §4.4 | compass 検証済み教師信号 + オフライン再生で slow 層超え | — | 着手条件が開くまで設計もしない |

### 6.3 未解決の設計質問（全節の open questions を統合・重複排除）

以下は本計画レビューで**解決済みのため削除**した項目: (a) window 層の着手トリガ定義（→ §5.1 M6 entry に一本化）、(b) between-K compass 較正ゲートの判定式・閾値設計（→ §5.2 G-K に登録・固定済み）、(c) GPU レーンの着手優先度（→ GPU-A〜D の entry 条件で確定）、(d) guide-A* バーストが slow/mid コアを「借用」する協調プロトコル（→ 常駐プール廃止・fork-join 化で問題ごと消滅、§4.1）。

**アーキテクチャ / core:**
1. slow 層の予算 slice（call 予算の何 % を Φ場/容量推定に割くか）は per-map pin にするか固定にするか — FW 修理義務の後継（mid/guide_supply）との予算配分が未確定。
2. `GuidePath.cells` の kMaxGuideLen 固定長は orz 級の長経路（数百セル）で足りるか — 分割 guide（region 単位の中継）にするかの決定が static/RegionGraph 設計に波及。
3. SupplyLedger の履歴 ring（64 snapshots）が G-K の判定材料として十分か（何 K 点 × 何 window を保持すべきか）。
4. G-K を最初に回す map の選定（判定式・閾値・sweep 点は §5.2 に固定済み — 残課題は実施 map のみ）。

**テレメトリ / リプレイ:**
5. リプレイ記録フォーマットにおける delay reveal の最小十分表現（分布パラメータではなく実現イベント列として何を持てば決定的リプレイに足りるか）。
6. iron 級 10k agents での ledger スレッドローカル・マージのバリア位置とコスト実測（exec は毎 tick 呼ばれるため、tick 境界マージが 1% オーバーヘッド予算に収まるか）。
7. trace.h 互換キーを維持しつつ rovnou 独自イベント語彙をどこまで増やすか — scripts/trace_view.py / microscope 系ツールの流用範囲の線引き。

**実行意味論 / delay:**
8. instance ファイル / SharedEnv から delay パラメータ（p, duration 分布）や max_counter d が実行時に直接読めるか — 読めるなら §3.2.2 のオンライン同定は検証用フォールバックに格下げできる（フレームワーク API の確認が必要）。
9. 部分コミット採用（§3.5）の「conflict group 単位で閉じる」は、フレームワークの staged-queue 差し替え API が agent 毎独立更新を許すかに依存する — 全 agent 一括でしか差し替えられない場合は「全採用 or 全 stale」の二値になる。
10. poisson 発生モデルで同一 agent への複数イベント/tick が仕様上ありうるか（「nested delay 無し」との整合）— exposure 分母の定義に影響。
11. M6 entry の 2 トリガ閾値（`staged_depth_p50 ≥ 2×steps_min`、`go_rate < 85%`）は仮置き — box 実測での較正が必要（較正後も正本は M6 行のまま。閾値変更は新ゲート名で登録、§5.2 の規律と同じ）。
12. soft-budget 劣化モード（§3.5）の「安全性証明済み agent のみ GO」が rand の priority-inversion を劣化モード中に再導入しないか — 劣化発火時の go_rate を KPI で監視して判定。

**並列 / GPU:**
13. 評価 docker/コンテナで `sched_setaffinity` が実際に効くか（affinity knob の A/B を組む前に eval 相当環境で確認が必要）。
14. A10G の実効 PCIe 帯域と cudaMemcpy レイテンシの実測（§4.4 の ~1ms/13.6MB は理論値。GPU-B の書き戻しバッチサイズはこれで決まる）。
15. slow 層（容量流→Φ）の CPU fork-join 実装が ~100–500 tick 窓に収まるかの実測 — 収まるなら GPU-A は起工前に丸ごと不要になる（GPU-A entry の分水嶺）。
16. rovnou の flow 反復で固定反復回数 + 固定 reduce 順による CPU/GPU bit 一致が実際に成立するか（不成立なら Φ 量子化後一致ゲートの量子化粒度を別途設計、§4.5）。
17. preprocess 30 分予算の配分: orz 9.3GB 全対を CPU 構築した場合の実測時間（GPU-B の必要性判定の分水嶺）。

**ゲート / 移行:**
18. orz-proxy_3600 の具体的インスタンス定義（orz900d の縮約方法: 部分切り出しか fleet だけ 3600 に振るか）は M0 で確定が必要 — 既存 example_problems に該当がなければ生成スクリプトを M0 成果物に含めるべきか。
19. M1 perf floor の X µs/tick は incumbent の per-tick 実測から凍結する方針だが、10k agents 級の合成 grid での incumbent 計測値がまだ台帳にない（M1 で先に測る）。
20. G-K の rand 側 sweep 点 {200,400,600,700} は NMS の RANDOM 400/700 pin に合わせた仮置き — rand-proxy のフリート上限に応じて調整余地あり。
21. dyn_fleet rotation（a043b50）の orz ゲートの結果次第で、§5.3.2 の「再ゲート」分類が「移送」に変わる可能性（incumbent lane からの追記条項）。






