# rovnou 実装計画 V4 — 2x プログラム（K×rate の平衡点を動かす）

**位置づけ**: 本書は `IMPLEMENTATION_PLAN_V3.md` を置き換える**マスター計画**。指令は「dp_fork 比 2 倍以上の効率」。本書はまず **2x が物理的にどこに実在するか**を実測から特定し（§0）、そこに届くアーキテクチャを 0 から設計し直す（§2）。V3 の S-1 系（dense クラスタの残ギャップ 19pt）は Track B として編入（§3.7、dp_fork 現物照合による訂正込み）。V1/V2/V3 は歴史記録として不変。

**規律（不変）**: 暦日・工数なし。全ゲートに事前登録 kill。判定 = frozen-binary paired numTaskFinished（3000t×8、orz 系 5000t、終値+傾き）+ メカニズム計器。default-OFF・incumbent バイト同一・提出スコア単調性（dp_fork を下回る物は出荷しない）。

---

## §0 2x の物理学 — どこに 2 倍が実在するか（正直な回答を先に）

**throughput = K（実効稼働数）× rate（1 体あたり完了率）**。実測群:

- dp_fork の orz 運転点: **K=1200 pin、agent は 94% productive、0.31/tick 平衡** — per-agent 側はほぼ物理天井。**per-agent の賢さに 2x は無い**（O-1 反証・selection ceiling・errand look-through null と整合）。
- インスタンスの隠れ艦隊は **N≈5000–6500**。dp_fork が 1200 で止まるのは「それ以上で rate が崩壊する」から（rand 実測: K 曲線は 800 で peak 1109 → 1500 で 793 に崩壊）。
- **∴ 2x = K の解放**: K=3000 × rate 0.25（−20% 許容）= 1200×0.31 比 **2.02x**。2 倍は「速く歩く」ではなく「2.5 倍の艦隊を 8 割の効率で回す」に等しい。
- 外部実証: NMS-2024 は orz で **+81%（20,899 tasks）** = 静的場による fleet unlock。GAME 系で**交互一方通行格子 +42%**。大会ボード: field/open クラスタの首位は我々の **1.84x**（= 2x 級は実在する到達点）、fulfill 1.36x、room **0.99x（我々がほぼ首位 = 伸び代なし）**。

### 0.1 クラスタ別の正直な目標表（事前宣言）

| クラスタ | 現在（rovnou vs dp_fork） | 2x の物理的可否 | V4 目標 |
|---|---|---|---|
| **game/orz・bos・rand 大**（field/open、board 1.84x） | orz ≈96%（5000t cap1200） | **可**（K unlock ×格子 ×骨格供給。NMS +81% が実証） | **dp_fork 比 ≥2.0x @5000t**（本計画の主戦場） |
| warehouse/fulfill（board 1.36x） | **81.1%**（M1 確定: 4022 vs 4960、8/8 p=0.0078） | 不可（board 天井 1.36x — 2x は世界一超え） | parity → +20%（Track B: S-1） |
| room/maze | room ≈parity / maze ≈50% | 不可（room は cap100 最適・congestion-bound・board 0.99） | maze の 50% 回収 + room parity 維持 |

rate 崩壊（高 K）の実測メカニズムは 4 つで、§2 の 4 本柱と 1:1 対応する:
①供給崩壊（K 1200→1800 で supply 55%→8%; budget 2k で 8.9%）②per-agent 計画コストの O(K) スケール ③head-on/choke・portal 飽和 ④TPG 連鎖 stall（orz EXEC-STOP 6.4→21.3%）。

---

## §1 なぜ「現行の続き」では 2x に届かないか

1. **dp_fork の構造限界**: guide A* も FW 修復（400/cycle）も per-agent × 毎 cycle = O(K)。K=1200 が経済限界で、それが cap pin の正体。この線の延長（= Track B の完遂）は **parity 到達器であって 2x 器ではない**。
2. **rovnou 現行も同じ罠**: 供給は per-agent A*（budget 2k で 8.9%）。K 軸の過去の kill（「全 cap で負け」）は **≤1200 の実測**であり、そこは dp_fork の土俵。**2x の戦場は K>1200 で、両レーンとも未開拓**（M3 kill の誤読防止 — 「>1200 を支える機構を作っても無駄」という実測は存在しない）。
3. **rovnou だけが持つ 2x-enabling 資産**: portal gate kernel — h 厳密（h/true=1.0000）・**O(gates) メモリ（tile64 で 5,458 gates、0.026MiB/goal、build 1.5ms p50）**・orz 5000t を生き残る唯一のアーム。供給とルーティングの単位を「agent」から「構造」へ変える土台はこれ以外に無い。

---

## §2 アーキテクチャ（0 から再考した 4 本柱 + 継承基盤）

### 柱 A — 共有ルート骨格（portal-skeleton supply）: 供給の単位を変える
- **何を捨てるか**: per-agent guide A* を高 K の供給主経路として使うこと（8.9%@2k の崩壊源）。
- **置換**: gate-graph 上で **(region-pair) ごとの priced 経路束（骨格）** を epoch 単位に一括計算（fork-join・決定論・固定順 reduce）。agent は「骨格に乗る」+「region 内の短い stitch」のみ per-agent 計算。供給コスト = **O(gates 束/epoch + K×局所)** — K に対し実質フラット。
- 旧 M2「flow 分解」の正しい実装形であり、S-1 のコミットメント対象（= 経路オブジェクト）もこの骨格になる（Track A/B が同一資産に合流）。
- 需要は scheduler の errand 列から region-pair 行列として集計（柱 D と共有）。

### 柱 B — 交互一方通行格子（open-map lattice）: 容量の構造的倍化
- NMS 実測 **+42%（GAME）**。corridor 検出 lanes は orz/bos で**誤り**と監査済み（検出ベースは通用しない）→ 検出せず**幾何規則で課す**: 行・列の交互方向割当（portal 幅・接続性を保存、weights=非マスク なので非連結化しない — lanes 移植の教訓踏襲）。
- static / preprocess O(cells)、`LORR_ROVNOU_LATTICE`（default OFF）、dispatch: large-open クラスのみ。head-on を構造的に消し、③の飽和天井を引き上げる。

### 柱 C — 供給結合 admission（M3 の復活。前提を新調）
- admit 条件: 限界完了レート > 0（G-K 較正済み compass）AND supply_ratio ≥ θ AND portal 飽和 p95 ≤ φ。evict = 低トラフィック depot-drift（room congealing 教訓）。admit-slow / evict-fast の非対称は V1 設計を踏襲。
- **G-K 較正ゲート（V1 §5.2 の登録簿のまま）が前提**: 符号一致 ≥80% かつ Spearman ρ≥0.6、kill ρ<0.4。
- K を 1200 → 1800 → 2500 → 3600 と制御で登る。柱 A/B が立つ前に単独で回さない（旧 M3 kill の再演防止）。

### 柱 D — スケールするスケジューラ（NMS 実測要素の移植）
- closest-to-completing の**動的再選択** + **task stealing** + 地域 quota（柱 A の region 構造・需要行列を共有）。高 K では「どの task を誰が」の自由度が rate を支配する（NMS audit の勝ち筋リストそのまま）。
- 注意: scheduler 単独軸は fulfill で closed 済み — **高 K 文脈でのみ**意味を持つ（entry を K≥1800 に固定）。

### 継承基盤（変えない — 反証を生き延びた資産）
PIBT fast 核（cell 空間、arena +383%）/ EXEC_COMPAT（step0、default ON）/ X-1b 場予算 deadline（+12.0%）/ 構造 dispatch / portal kernel / fork-join 決定論（T=1..24 byte 同一、供給 6.1x）/ L-1 判定プロトコル / 計測宗教一式。墓標も不変: racing・within-run SA・window・スカラー Φ・region price・step-penalty・orientation 回収・≤1200 cap 制御。

---

## §3 ゲート DAG（測定が先、建設は後）

```
G2X-0 K-ladder 計測（コード変更ゼロ・最初に実行・本計画のコンパス）
 ├→ 柱B lattice ──→ G2X-1（単体 paired）
 ├→ 柱A 骨格供給 ──→ G2X-2（供給率 90% @N3600 = 旧 M2 ゲート）
 │        └→（G-K 較正）→ 柱C admission ──→ G2X-3（K 単調増 & +30%）
 ├→ 柱D scheduler ──→ G2X-4（高 K 限定）
 └→ G2X-5 統合 + 10k-tick 実走 + 提出ゲート
Track B（V3 編入・並行）: S-1a(gp) → S-1b/c → C-1c → M-maze
```

**更新則**: 各柱の着地ごとに G2X-0 の ladder を再計測し、「崩壊点が右に動いたか」で柱の実効性を判定する（終値だけの勝ち負けにしない）。

### G2X-0 — K-ladder（今すぐ・両レーン・計測のみ）
| 項目 | 内容 |
|---|---|
| 実行 | orz-proxy_3600 + orz-t2000 で `LORR_CAP ∈ {1200,1800,2500,3600}`（scheduler knob、両レーン共通に効く実測済み）× {dp_fork, rovnou+PORTAL=1} × 5000t × 3 seeds（screening）→ 有望点のみ 8 seeds |
| 出すもの | rate(K) 曲線・崩壊点・supply_ratio(K)・EXEC-STOP%(K)・portal 飽和(K)。**2x の頭金が「どの K でどの機構から」失われるかの台帳** |
| exit | 曲線が台帳化され、柱 A–D の効果予測が数値で事前宣言できる状態 |
| kill | なし（計測）。ただし両レーンとも 3600 で 1200 比 −50% 超の崩壊なら、θ/φ の初期値をここから逆算 |

### G2X-1 — lattice 単体
entry: なし（static、即実装可）。exit: orz {1800, 3600} × 5000t paired で **≥+15%**（NMS +42% の半分を下限に事前宣言）かつ迂回率計器（moves/task）が +10% 以内。kill: 3 設計 iter で +5% 未満 → open-map の方向場は骨格価格（柱 A 内蔵）に一本化。

### G2X-2 — 骨格供給
entry: G2X-0。exit: **supply_ratio ≥90% @N=3600、wall 中立**（旧 M2 ゲート数値そのまま）AND K=1200 で tasks 非退行 AND 骨格追従が Track B の gp 計器（survival ≥5 call / deviation ≤20%）を満たす。kill: 3 iter で 60% 未満 → per-agent 供給の budget 増（5–10 万 expansions、並列 6.1x で wall 中立）で代替可能か **1 回だけ**確認し、良い方を採用。

### G2X-3 — admission（K を登る）
entry: G2X-2 pass AND G-K pass。exit: K ladder が 2500 まで単調増、**cap1200 比 ≥+30% @5000t**（2x への中間点）。kill: supply≥90% でも flat → K 軸 park（V1 M3 kill 文言継承）。その場合 2x 目標は柱 B+D+Track B の積に切替え、到達上限を ladder から数値で報告（誤魔化さない）。

### G2X-4 — scheduler at scale
entry: K≥1800 が安定（G2X-3 中間）。exit: steal+dynamic ON/OFF paired が高 K で ≥+5%。kill: null → NMS 要素は cap 側だけ採用。

### G2X-5 — 統合・長尺・提出
orz-t2000 の 10k-tick 変種を関門に（傾き KPI 必須）。提出ゲート: box → 実提出 → 隠し eval 非退行（per-map flip のみ）。

### §3.7 Track B（V3 §3–5 の編入 + 現物訂正）
- **S-1a は dp_fork 現物照合済みの 2 アーム**: `PATH_MODE=gp`（**忠実形**: score = d2p(c) + togo。d2p = 経路 cursor 前方区間への遅延多始点 BFS 距離・キャップ付き、togo = 最近傍経路セルの残長 — `default_planner/heuristics.cpp:139-175` / `src/dp_fork/pibt.cpp:92-125` で確認。**traj がある限り全マップで有効**、is_large_map(>90k cells) が変えるのは no-traj フォールバックのみ）/ `PATH_MODE=blend`（V3 の β 形 = 変種。following 中も live 価格を見られる固有価値）。default=gp（忠実移植優先の歴史則: lanes/flow は忠実で勝ち、変種は死んだ）。**「β→∞ は gp に漸近」は不成立**（尾項が togo vs h_field で異なる）— 両形を直接測る。
- ゲート・kill・RED リストは V3 §3.3 + 追加 2 テスト（gp 厳密値・フォールバック発火カウンタ）。2 設計イテレーション上限。
- C-1c チョーク飽和価格 / M-maze 診断 / P-1 ship 経路（warehouse dev-pin: lanes + flow p8 t8 + deadline — M1 確定 81.1% により **提出 flip はせず dev-pin のみ**）は V3 §4–5 のまま。

---

## §4 成立性（32vCPU / 64–128GB での予算）

| 項目 | 見積（実測ベース） |
|---|---|
| 骨格計算 | gates 5,458（tile64）。region-pair 需要クラスへの priced 多始点 Dijkstra 束 = 数百 build/epoch × 1.5ms p50 → **秒級/epoch、fork-join で更に /8**。epoch = flow_period 系列（~8 call）に同期 |
| lattice | preprocess O(cells)、実行時コストゼロ（静的 edge weight） |
| K=3600 の PIBT | work_limit 32N ≈ 115k 候補評価 — orz-proxy_3600 は現行で完走実績あり。exec は O(N+conflicts) |
| メモリ | portal 化済みで per-goal 0.026MiB — goal 数・K に対する線形爆発は解消済み（20.9GB→0 実測）。骨格は (region-pair) 束で gates 線形 |
| deadline | X-1b の場予算通貨に骨格 build units を算入（同じ劣化梯子: 骨格未構築 region は portal h 直行） |

---

## §5 リスク台帳（top 8）

| # | リスク | 検出 | 緩和 |
|---|---|---|---|
| 1 | 高 K で TPG 連鎖が新崩壊様式（EXEC-STOP 傾き悪化） | G2X-0 の EXEC-STOP%(K) 列 | exec-compat head-movers 監視、admission の φ（飽和上限）に組込み |
| 2 | lattice が我々の task 分布で再現しない（NMS の +42% は 2024 インスタンス） | G2X-1 paired + moves/task | kill 条項（3 iter +5% 未満で撤退）を事前宣言 |
| 3 | 骨格が粗くて中心に束ねる（region price の brake 再演） | 骨格生成を priced（portal price 内蔵）にして strict-descent assert | 「価格は距離場の中」の法則を骨格にも適用（テストで固定） |
| 4 | G-K 不成立（K 跨ぎ compass 無効） | 較正ゲート ρ<0.4 | admission を静的 K 掃引 pin に縮退（ladder が正なら 2x は拾える） |
| 5 | 供給 90% でも rate 崩壊が物理（K×rate の積が伸びない） | G2X-3 flat | 正直に park し、到達上限を数値で報告（board 1.84x が上限仮説の反証材料になる） |
| 6 | 2x が open クラスタ限定であることの期待値 | — | §0.1 で事前宣言済み（warehouse/room に 2x は無い） |
| 7 | 10k-tick 固有の未知（3000/5000t で不可視） | G2X-5 の 10k 関門 + 傾き KPI | orz-t2000 10k 化を先に配線（L-1 の残項目） |
| 8 | Track A/B の資源稀釈 | 進捗レビューで WIP>2 検出 | Track B は S-1a の 2 iter 上限厳守。主資源は柱 A/B へ |

---

## §6 直近の実行順序（依存順）

1. **G2X-0 K-ladder**（リモート計測のみ・コード変更ゼロ）— 本計画のコンパスを最初に置く
2. **Track B S-1a**（承認済み、ローカル実装で並行）— gp 忠実形 2 アーム
3. **柱 B lattice**（static・RED 先行）→ G2X-1
4. **柱 A 骨格**（RED 先行: 束の決定論・保存則・priced descent）→ G2X-2 → **G-K** → **柱 C** → G2X-3
5. 柱 D → G2X-4、統合 → G2X-5
6. P-1（warehouse dev-pin 配線 — M1 確定 81.1%）

## 付録 — 根拠台帳（本書の全数値の出典）
隠れ艦隊 5000–6500 / 94% productive / 0.31平衡: orz root cause 台帳。K 1200→1800 supply 55→8%: V1 §M2。supply 0.0885@2k/0.357@20k/1.0@200k・並列 6.1x: PAR-2 判定。rand K peak 800→collapse 1500: K* curve 台帳。NMS +81% (20,899)・cap 2500/6500 +19%・lattice +42%・dynamic select/steal・push bound: NMS-2024 audit。board 1.84/1.36/0.99: 大会 ledger（7th, 5.628）。orz/bos lanes WRONG: lanes 構造監査。portal 諸元（5,458 gates・0.026MiB/goal・1.5ms p50・h/true=1.0000・20.9GB→0・5000t 唯一生存）: portal kernel 判定 + R3。M1 81.1%（4022 vs 4960.3、8/8 p=0.0078）: 本セッション確定。EXEC-STOP 6.4→21.3%: orz 長尺台帳。warehouse +22.2% 経路（cadence+prewarm+budget）: Phase 0–4 判定。get_gp_h = d2p+togo: 現物照合（heuristics.cpp:139-175 / pibt.cpp:92-125）。
