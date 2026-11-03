# rovnou — FLOW-MPC planner stack, built from zero

問題設定（LoRR 2026）だけから再設計した新スタック。dp_fork とは独立（コード・テスト・ビルド全て分離）。
設計根拠は `docs/REDESIGN_FROM_SCRATCH.md`、実測法則は memory 台帳（two-condition law / selection
ceiling / 崩壊法則 map-conditional / K×rate 構造）。

## アーキテクチャ（タイムスケール階層）

```
静的層  (preprocess): grid 解析・回廊/容量抽出・重み付き全対オラクル
遅い層  (~100 tick) : 容量制約つき多品種流 → 持続的方向場 Φ（compass = realized completions）
中間層  (~10 tick)  : 需要整形 scheduler（地域 quota × 容量余裕）・K* コントローラ・guide 分解
速い層  (毎 tick)   : 反復版 PIBT 1-step + time-window 予約（executor 層は存在しない）
```

## 設計原則（実測事故からの憲法）

1. **凍結 config**: env は `EpisodeConfig::resolve()` で一度だけ解決。内側ループでの getenv は禁止
   （hot-path getenv 事故 2 件 — pibt ×2/call と flow_at ×24threads = iron −52% — の再発防止）。
2. **純粋ヘッダ・framework 非依存**: core/ は stdlib のみ。全モジュールが単体テスト可能。
3. **再帰禁止**: PIBT の優先度継承は明示スタックの反復実装 + 総仕事量 bound
   （causalPIBT の stack-overflow クラスを構造的に根絶）。
4. **タイムスケールで並列化**（racing はしない — selection ceiling を踏まない）。
5. **場は持続オブジェクト**（two-condition law の持続次元を型として持つ）。

## ディレクトリ

```
rovnou/
  core/      型、凍結 EpisodeConfig、FleetState、oracle、反復 PIBT、決定論 RNG
  static/    RegionGraph など preprocess 成果物の純粋データ構造
  slow/      capacity estimator と persistent FieldPhi
  mid/       SupplyLedger、K* controller、demand shaping、guide pool/pipeline
  fast/      causalPIBT wrapper、push bound、guide following
  exec/      thin GO/STOP、delay estimator、conditional window reservation
  telemetry/ [Knobs]、counter、KPI、trace schema
  sim/       内製ミニシミュレータ
  tests/     CTest 名前空間 `rovnou.*` の standalone テスト
```

## ビルドとテスト

```bash
make -C rovnou test

cmake -S rovnou -B rovnou/build-cmake -DROVNOU_BUILD_TESTS=ON
cmake --build rovnou/build-cmake
ctest --test-dir rovnou/build-cmake --output-on-failure
```

## 実装済みの核

- M0: standalone CMake/Makefile、adapter seam、telemetry counter/KPI/banner、determinism guard、golden replay、bench parsers、`verify_knobs.py` 登録。
- M0 toolchain: C++ `rovnou_preprocess --self-test`、CMake/Makefile tool registration、C++ AgentTickLedger の総和不変量。
- M1: framework-free grid/oracle、反復 PIBT、microsim の safety/determinism harness、root `lifelong` への default-OFF adapter TU 同居、planner/scheduler/executor bridge seam。
- M2 foundation: SupplyLedger、capacity-aware demand shaping、capacity-capped region OD flow decomposition、value-style K* controller、deterministic guide-path supply、batch GuidePathPool update。
- Static/slow foundation: map signature、StaticData preprocess bundle、preprocess CLI、connected-component RegionGraph builder、open-map partition、landmark lower-bound oracle、capacity EWMA、versioned FieldPhi、CompletionCompass/G-K calibration helper。
- E2 foundation: 3-tick atomic action、delay trace replay、vertex/swap safety guard を持つ `TimedArena`。
- E2 adversarial foundation: deterministic near-goal delay injector。
- PAR-1 foundation: call 内 fork-join seam と T=1/T=24 byte-identical test。
- PAR-2 foundation: deterministic guide-path burst supply with T=1/T=24 identical paths.
- Fast pipeline foundation: guide cursor から staged queue を作る CommitAssembler、cursor-only fast write、pipeline KPI observation。
- Exec foundation: delay/queue/safety/order/swap を分類する thin GoStop arbiter、online delay rate/duration estimator。

未実装の本番 planner 置換は live adapter dispatch 以降。現時点では root の `[Knobs]` banner で rovnou dev env intent を検証できるが、`LORR_ROVNOU=on` でも incumbent の planner/scheduler/executor 出力はまだ置換しない。
未証明の gate は M1 parity、M2 orz-proxy_3600 supply ≥90%、M3 K* curve、M4/M5 paired map wins、M6 conditional window entry。
