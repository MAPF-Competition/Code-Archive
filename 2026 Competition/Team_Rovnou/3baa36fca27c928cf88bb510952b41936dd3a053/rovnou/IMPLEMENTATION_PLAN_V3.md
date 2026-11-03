# rovnou 実装計画 V3 — 経路の一級市民化（S-1 中心）とアーキテクチャ評決

**位置づけ**: 本書は `IMPLEMENTATION_PLAN_V2.md`（V2）を置き換える**正本**。V1/V2 は歴史記録として不変。V2 のうち **A1（orientation=ギャップ全量）・O-1・C-1b の診断は Phase 0–4 の実測で反証され失効**した（§1 訂正表）。V2 の L-1（長尺プロトコル）・X-1（成立、+12.0%）・P-1（ship 経路）・墓標一覧・計測規約は**引き続き有効**。

**本書の直接の出発点**（すべて実測、2026-07-10 Phase 0–4 判定）:
- warehouse **+22.2%**（lanes-only 3212.1 → 3926.1、3000t×8 seeds、8/8、sign-test p=0.0078）— ただし経路は計画の予測と違った（犯人は予算、§1-C）
- X-1b deadline（場ビルドを通貨に）単独 **+12.0%**（4/4 seeds、CI 0 除外）
- O-1 orientation kernel **反証**（facing loss 23.8→25.3% に増加、random/maze null、warehouse は 4×場コストで timeout → degrade ladder で救済）
- C-1b Gauss-Seidel **null**（random −0.3% p=1.0 / warehouse +1.7% Jacobi 側 p=1.0）
- R-C1a portal price **不発**（nonzero=5/170、price_p50=p95=0 — N=1800 では占有が価格閾値に届かない）
- PlanViz 目視（warehouse t≈2000）: **上下開放バンドと左下に艦隊がプール／少数の縦連絡路に数珠つなぎのキュー／棚内アイルはほぼ空／Next Errand は棚全域に分布** — capacity audit の実測「top-10% チョーク = 占有の 68%（lanes 後も）」と一致

**規律**: 暦日・工数なし。全ゲートに事前登録の kill。判定は frozen-binary paired numTaskFinished（3000t×8 seeds、orz 系 5000t）+ メカニズム計器の併読。default-OFF、incumbent バイト同一維持。

---

## §0 アーキテクチャ評決（ユーザ質問への直接回答）

**評決: アーキテクチャは「0 からやり直すべき誤り」ではない。ただし 1 層が欠けており、その欠落が残ギャップの主部を説明する。欠けているのは「経路（path）が一級市民でない」こと — 恒久的な経路オブジェクトへのコミットメントと、その修復ループが live 経路に存在しない。**

### 0.1 土台が健全である証拠
- fast 核（PIBT + 距離場 + 契約適応）: orz ≈ parity（3600 体 proxy p=1.0 / 5000t −3.7%）、room ≈ parity、random 92.5%。距離場に正しい項（lanes/flow/deadline）を足すたびに単調に閉じてきた（warehouse 13→57→81%）。
- 基盤資産は反証を生き延びた: portal gate kernel（h/true=1.0000、gcache 20.9GB→0、orz 5000t 唯一生存）、構造 dispatch（choke 0.023/0.703 vs 閾値 0.15）、EXEC_COMPAT（maze 36→147）、X-1b deadline（+12.0%）、fork-join 決定論（T=1..24 byte 同一、供給 6.1x）。
- 計測基盤そのものが最大の資産（本 3 日間の全根因はこれが発見した）。

### 0.2 欠けている 1 層の証拠（= S-1 昇格の根拠）
- dp_fork は **FWkept% 78–79 を全 4 消去アームで維持**（FW=0 / SG=0 / 両 off でも）。rovnou は 70.6。価格でも場でもなく「**Stage1 guide path にコミットして追従し、逸脱を毎 cycle 400 体修復する**」構造だけが dp_fork に残る差分。
- random の中心プール: λ +26%（経路の中央滲み）。O-1 反証により W 側（orientation）は回収不能と確定 → 残る因果は λ 側 = コミットメント。
- warehouse の目視パターン（周縁ヘルディング + 少数入口のキュー）は「greedy h 降下が lanes の against 罰を嫌って周縁へ逃げ、コミットされた分散経路を持たない」振る舞いそのもの。
- move% 消去分解の**構造残差 4.2pt**（FW 1.3 + SG 2.4 と加法、相互作用なし）が未回収のまま残っている。

### 0.3 「0 から再構築」を今やらない理由
1. **rovnou 自体が「0 から再構築」の教訓**: 中心仮説（supply→K* / スカラー Φ / window / orientation）は全て実測で死に、生き残ったのは「dp_fork の実証機構の移植」と「計測基盤」だった。新しい 0 起点にはこれらを上回る証拠つきテーゼが存在しない。
2. 資産の破棄コスト: portal kernel / dispatch / deadline / 決定論ハーネスは再構築しても同じ形に戻る（= 再構築ではなく再実装になる）。
3. 残ギャップは層別に帰属済み（§2）で、全域の作り直しを要求する形をしていない。

**ただし §6 に「条件付き再構築」の設計と数値トリガを置く**（S-1 と C-1c が事前登録の kill を踏んだ場合の 2 分岐）。本書の主賭け金はあくまで S-1。

---

## §1 実測公理の訂正（V2 → V3。次のセッションを同じ穴に落とさないための正本）

| # | V2 の主張 | V3 の訂正 | 実測根拠 |
|---|---|---|---|
| A1' | 「orientation が move% ギャップの全量（facing loss 22.9% は回収可能）」 | **誤り**。22.9% は「cell 空間の決定 vs action 空間の予約」の**会計上の定義差**であり回収可能チャネルではない。h_ori を正しく動かすと facing loss はむしろ**増える**（23.8→25.3% — 総アクション最小なら回転を選ぶのが正しいから）。`pibt_wants == movers_pre` ゲートは**定義上達成不能**（dp_fork の 0 は行動空間予約の定義値）。 | O-1 判定 run（random null / maze 3000t null） |
| O-1 墓標 | stay = h_ori(u,o)（「+wait 1 は共通項なので省略可」） | **V2 の式が凍結の直接原因**（本計画書筆者の誤り）。Bellman 恒等式 h_ori(u,o) = min_c[turns+1+h_ori(c,d)] により stay が最良 move と厳密同点 → セル id タイブレークで全員停止（random 400 frozen / 7 tasks）。**wait も 1 アクション払う**が正。修正後も e2e null のため ORI_H は default OFF で封印。単位を混ぜる縮退（場だけ legacy に落とす）は 1/4 回転=stay 同点で TURN_COST 凍結を再発させる — **落とすときはスコア関数ごと**（degrade ladder 実装済み）。 | c8d6c9c / 69ac71f |
| C-1b' | 「warehouse の 700t 無完了は Jacobi 一斉迂回。治療 = Gauss-Seidel」 | **誤り**。犯人は**予算**: 初回 plan call が場ビルドに 104M work units（予算 9.84M の 10.6 倍）を課金、2,436/2,500 builds が拒否不能 base 場だった。GS は null（random −0.3% / warehouse +1.7% Jacobi 側、p=1.0）。**治療 = cadence（FLOW_PERIOD=8）+ 並列 prewarm（THREADS=8）+ 場予算（DEADLINE）** → lanes-only 435 → 583（+34%）→ 662（+12.0%）、3000t 判定 +22.2%。「機構が重すぎる」と言う前に cadence と budget を疑え — 旧ラベル「warehouse+flow=PERF 限界」は artifact。 | dc4f041 / 1431b86 / 3000t×8 判定 |
| X-1a 墓標 | 「deadline は PIBT work をスケールすれば発火する」 | 恒偽だった: min_limit=32N が base=max(4000,32N) と一致し、**N≥125 で cut() が恒偽**（「本番は常に 1000ms」も偽 — 実測 488–948ms）。正しい通貨は**場ビルド units**。 | 1431b86 |
| A5 追補 | 価格勝敗表 | 追加 3 行: **GS batching = null（封印、flow_batch=0 が旧場を pin）**／**portal price = 低占有で不発**（N=1800 で occ_p95 ≈5%、nonzero 5/170 — 機構欠陥ではなく信号不足。高 N か価格カーブ敏感化が前提）／**X-1b 場予算 = +12.0% 実勝ち**（劣化はスループットを上げ得る — 全場を作るより一部を諦めて完走が勝ち）。 | R3 / Phase 0–4 |
| 計器 | — | 訂正 2 件を規約化: degraded_goals は**goal 数**を数える（クエリ数だと 2500 goal に対し 45,118 と水増し）／goals= は oriented キャッシュを含む（2.6GB 保持中に 0 を報告していた）。 | 70cdbe7 |

**V2 から不変のもの**: 実行契約（W 非 stage・削除・逐次 TPG）と EXEC_COMPAT 恒久化／深化禁止（−17% 両レーン）／L-1 判定プロトコル（3000t/5000t + 傾き KPI）／K*・window・スカラー Φ・region price・step-penalty の墓標群／「価格は距離場の中（reroute 形）でのみ」の法則。

---

## §2 現在地スコアボードと残ギャップの帰属

| map | rovnou 最新 | dp_fork | 比 | 残ギャップの帰属仮説（優先順） |
|---|---|---|---|---|
| warehouse | 3926 @3000t（lanes+flow p8 t8+deadline） | M1 で直接計測中（3000t×8 paired 実行中） | ~81%* | ①経路コミットメント不在（周縁ヘルディング）②チョーク入口キュー（same-direction、counter-flow 価格に不可視）→ §3/§4 |
| random | 700.8 @1000t / 減衰なし | 758 | 92.5% | ①コミットメント（λ+26% 中心滲み）→ §3 |
| maze | 147 | ≈292 | **≈50%** | 未診断（最大の相対ギャップ）。仮説: 回廊での方向持続＝コミットメント → §5 で診断してから S-1 proxy へ |
| orz | 5000t cap1200 で −3.7%、portal で メモリ死解消 | 1638.7 | ≈96% | 供給率 8.9–35.7%（budget 依存）+ コミットメント。price は現 N で信号なし |
| room | ≈385 @~1000t（旧構成） | ≈390 | ≈parity | 現構成で再計測のみ（低優先） |

\* M1（dp_fork vs 勝ち構成 warehouse 3000t×8）が確定値を与える。81% は 1000t 比の外挿。

**共通項は 1 つ**: どのマップでも残っているのは「経路が滲む／集中する」形の損失であり、W（滞留）側の犯人（orientation）は反証済み。**λ 側 = 経路コミットメント（S-1）が全マップ共通の主レバー**。

---

## §3 S-1: 経路の一級市民化（本計画の主賭け金）

### 3.1 なぜ前回の消費（guide_follow）は −8% だったか（死因解剖）
follow は**waypoint を goal に差し替える**強制追従だった: λ は改善（5.76 = dp_fork 帯）したが W が悪化（18.58）し tasks −8%。局所混雑で譲るべき場面でも waypoint に吸着し、逸脱すると 39.7%/call で経路ごと捨てた（生存 2.5 call）。**dp_fork は差し替えない**: PIBT 候補を dist2path でランクする**柔らかい追従**（`pibt.cpp get_gp_h`）+ 逸脱順に毎 cycle 400 体を**再計画する修復**（`flow.cpp update_fw_metrics_impl` の順序キー = deviation）。V3 はこの形を移植する。

### 3.2 設計（3 部品、いずれも既存資産の上に薄く載る）

**S-1a 柔らかい経路追従（waypoint 差し替えの置換）**
- PIBT 候補スコア: `score(c) = h_field(c → goal) + β · d2p(c)`。`d2p(c)` = 候補セル c から自分のコミット済み path の「cursor より先の区間」への距離（キャップ付き、小半径。パス区間はセル列なので per-step O(近傍×窓) で厳密計算可能 — 全セル BFS 不要）。stay も同式（stay の d2p は現在位置のそれ）。
- h_field は現行の priced field（lanes + flow + deadline 劣化）**そのまま** — 単位は同じセル距離なので O-1 の単位混合問題は起きない。
- β は per-map pin（sweep {0.5, 1, 2, 4}）。β=0 で現行と恒等（OFF アーム内蔵）。
- 禁止事項（事前登録）: waypoint の goal 差し替え復活／β を stay にだけ課す非対称（凍結の温床）。

**S-1b 逸脱ランク修復（FW 400/cycle 義務の後継）**
- 毎 call、pool の分類（missing / stale / deviation — 実装済み `GuideCursor::observe`）から **deviation 降順**で再供給キューを作り、既存の並列バースト（6.1x、budget 付き）で再計画。
- KPI（正準）: `repair_agents_per_call`（目標: dp_fork 400/cycle 相当を fleet 比で換算）、`deviation_rate`（39.7%/call → ≤20%）、`survival_calls`（2.5 → ≥5）、供給率。
- 経路の versioned pool・cursor 単調前進・dummy-goal 除外は実装済みのまま使う。

**S-1c 経路は priced field 上で生成（分散の源）**
- guide A*（供給側）の探索コストを goal_heuristic と同じ lanes+flow 込みの場に統一（現供給は素の BFS/A*）。これで経路自体がアイル間に分散し、warehouse の周縁ヘルディング・少数入口集中（§4 の視覚パターン）を経路生成の段階で崩す。
- flow_period と同じ cadence で価格スナップショットを共有（追加ビルドなし — prewarm 済みの場を読むだけ）。

### 3.3 ゲート（事前登録）
1. **機構**: `survival_calls ≥ 5` かつ `deviation_rate ≤ 20%` かつ `FWkept% ≥ 78`（dp_fork 帯。STAGE trace で測定）。
2. **中間**: random 中心 λ ≤ dp_fork +5%（HEAT）、warehouse の縦連絡路キュー長分布 p95 半減（audit の choke 占有カウンタ）。
3. **e2e**: random + warehouse + maze の paired ≥ +2%（3000t × 8 seeds）。β・repair budget の sweep は各 1 回まで（計 2 設計イテレーション上限）。
- **kill**: 2 イテレーションで (3) 不成立 → S-1 park（供給率 KPI のみ常設）。**§6 の条件付き再構築トリガが開く**。
- [Knobs]: `LORR_ROVNOU_PATH`（master、default OFF）+ `_PATH_BETA` / `_PATH_REPAIR_BUDGET`。banner/verify_knobs/bench -e/EXPECT 一式は既存流儀。

---

## §4 warehouse 残差: C-1c チョーク飽和価格（S-1 と直交、視覚パターンの直撃）

- **事実**: 目視の「少数の縦連絡路に数珠つなぎ」= same-direction キュー。現 flow は counter-flow（対向）項のみで**同方向の飽和に盲目**。audit 実測: チョークは door-local（top-10% chokes = 68% occupancy, post-lanes）→ 「regional でなく per-CHOKE で価格せよ」は audit の教訓そのまま。
- **設計**: choke セル（1-wide、audit の集合）に限り、`edge_cost += λ_choke · occ_EWMA(cell)` を**同じ距離場に**加算（reroute 形、in-field の法則遵守）。open セルには課さない（random の「密度は非因果」への防御）。cadence は flow_period と共有。
- **ゲート**: 診断先行 — 勝ち構成で choke 占有集中（68% 級）が残存することをカウンタで確認 → paired ≥ +2% over 勝ち構成（3000t×8）＋ 縦連絡路キュー p95 半減。**kill**: 迂回証拠（choke 占有分散）ありで tasks 不動 → 封印（fire-but-no-gain 型）。
- [Knobs]: `LORR_ROVNOU_CHOKE_PRICE` / `_CHOKE_LAMBDA`（default OFF）。

### 4.1 pin 表（M1 の結果で確定させる）
| 条件 | 措置 |
|---|---|
| M1 で rovnou ≥ dp_fork（paired 有意） | P-1 実装後、warehouse `run:true` + 勝ち構成 pin → **提出ゲート**（box→実提出→非退行） |
| M1 で 80% 級（現予想） | maps.yaml に**dev-pin のみ**（run:false のまま flow:true period:8 threads:8 deadline:true を既定化）— 以後の全 dev run が勝ち構成で走る。提出 flip はしない（下限 = dp_fork の不変量） |

---

## §5 M-maze: 最大の相対ギャップ（50%）の診断ゲート

- 内容: 勝ち構成知見の移植可否を**診断が先**（lanes は on/pen10 済み。flow は corridor で未検証、choke price は §4 の後）。3000t で ledger + `LORR_STAGE_TRACE` + audit を取り、損失の一次チャネル（QUEUE / EXEC-STOP / 供給 / 経路滲み）を確定する。
- 事前登録仮説: maze の残損失は回廊での**方向持続の欠如**（= コミットメント）— 成立なら maze は S-1 の第 3 proxy（§3.3 に含めてある）。反証なら独立ゲートを別途登録。
- kill: 診断で「maze 固有機構」が出た場合のみ新ゲートを起こす（推測での機構追加は禁止）。

---

## §6 条件付き再構築（S-1 と C-1c が両方 kill を踏んだ場合のみ開く）

**トリガ（数値で事前登録）**: §3.3 kill（2 イテレーションで e2e 不成立）**かつ** §4 kill。このとき「距離場 + 柔追従 + 修復」の枠内に残る手はなく、初めてアーキテクチャ次元の分岐に進む。2 案を**この順**で:

### R-a: op-macro 核の shadow 復活（低リスク・証拠ゲート付き）
- 対象: 旧 `docs/PLANNER_REWRITE_DESIGN.md` の L1.2（windowed macro-op rollout）— **アーカイブ由来で唯一まだ反証されていない機構**（cooperative exact-accept 系）。cell-PIBT の 1-step 決定を「複数アクションの op（回転込みのマクロ）」の逐次確定に置換する案。
- ただし**同設計の S2a shadow ゲートを一度も回していない**ので、live 化前に shadow のみ実施: 出力は commit しない並走で (i) wall-ms が 250ms 角予算内 (ii) `[OPGEN_SCORE]` rank 相関（committed-slot objective ↔ 実現 per-window tasks）**正**、の 2 条件。相関ゲートは事前登録済み閾値（selection-ceiling の corr<0.40 教訓を継承）。
- どちらか不成立 → R-a は建てない（racing/選抜系の墓標に接続するため）。

### R-b: dp_fork 収束（競技上の最終防衛線）
- rovnou を「計測・診断ハーネス + 部品庫」として凍結し、開発の主戦場を incumbent lane に戻す。移植候補: 構造 dispatch（未知マップの pin 一般化）、X-1b 型の場予算（dp_fork の guide A* deadline 側に同発想があるか監査）、HEAT/audit 計器群。
- 提出スコアの単調性（incumbent を下回らない）は全分岐で不変量 — **この分岐はスコアを失わない**（rovnou は default-OFF のまま）。

**明示的に選ばないもの**: 新しい 0 起点の第 3 アーキテクチャ（証拠なし）、orientation/action-space への再賭け（O-1 反証済み — R-a の op は「回転込みマクロの予約」であり h の orientation 化とは別物である点に注意）、K*/window/Φ の再訪。

---

## §7 実行順序（依存順・暦日なし）

1. **M1 完了処理**（実行中）: dp_fork vs 勝ち構成 warehouse 3000t×8 → §4.1 pin 表の行を確定。
2. **P-1 実装**（承認済み、3 条件付き: 明示 env 優先・sha256 off-identity・env なし正試験）→ §4.1 の dev-pin を配線。
3. **S-1a RED テスト**（t-wada 先行）: β=0 恒等 / d2p 厳密値（合成 path 上の全ケース）/ stay 対称性 / 決定論 2-run byte 一致。→ 実装 → random screening（1000t）→ 3 proxy 判定（3000t×8）。
4. **S-1b/S-1c** は S-1a の screening が生存した場合のみ順次（各 RED 先行）。
5. **C-1c 診断カウンタ**（choke 占有集中の残存確認）→ 成立時のみ価格実装。
6. **M-maze 診断 run**（ledger+stage-trace、3000t）— S-1 と並行可（読み取りのみ）。
7. R-C1a 再照準（orz-proxy_3600 probe）は S-1 系の合間のリモート空きで（優先度は S-1 > C-1c > C-1a）。
8. §6 は 3–5 の kill が両方成立した場合のみ。

**計測規約（再掲・不変）**: 判定 3000t×8（orz 5000t）、終値+傾きの 2 変数、全アーム --expect、counters は executed を数える、dev 単独 flip 禁止。

---

## §8 リスク台帳 V3

| # | リスク | 検出 | 緩和 |
|---|---|---|---|
| 1 | S-1a の β が「柔らか過ぎ=無効 / 硬過ぎ=follow −8% 再演」の谷しかない | sweep 2 点で単調 null | d2p のキャップ半径を第 2 軸に（sweep は 2 イテレーション上限内で設計） |
| 2 | 修復（S-1b）が supply 予算を食い、供給率が下がって逆効果 | 供給率 KPI と repair KPI の同時監視 | 修復は deviation 降順の**部分**修復（400/cycle 相当で打ち切り）。バースト並列で wall 中立 |
| 3 | d2p 計算がホットパス予算を破る | perf floor テスト（10k agents 合成）+ deadline 通貨に算入 | 窓付き厳密計算（パス区間×近傍のみ）。全セル BFS 禁止を RED テストで固定 |
| 4 | C-1c が random に漏れて「密度価格」化する | open マップで choke 集合が空であることの assert | choke セル限定を型で強制（audit 集合以外に λ_choke 不可視） |
| 5 | M1 が 81% を下回る（3000t で dp_fork が伸びる） | M1 の paired 結果 | pin 表は M1 確定値でのみ更新（外挿で書かない） |
| 6 | maze 診断が新機構を要求し scope が割れる | §5 kill 条項 | 「診断が出るまで機構を建てない」を条項化済み |
| 7 | S-1/C-1c 両 kill 後の R-a が相関ゲートで死に、手詰まりに見える | §6 の 2 条件 | R-b が常に開いている（スコア単調性は失われない）。「手詰まり=incumbent 継続」は敗北ではなく設計どおりの下限 |
| 8 | 本書自体の誤り（V2 の A1/O-1 の前例） | 各ゲートの機構カウンタが予測と逆に動く | 予測を事前宣言し（§3.3/§4）、逆に動いたら**計画を疑う**（V2→V3 と同じ手順で訂正表を残す） |

---

## 付録: 本書に至る反証の系譜（1 行サマリ）

supply→K*（M2/M3、cap 全域負け）→ スカラー Φ / region price（brake）→ window（両レーン −17%）→ orientation（O-1、Bellman 同点凍結と会計差の混同）→ GS（null）— **生き残った軸は「距離場に正しい項を足す」（lanes/flow/deadline/portal）と「計測」のみ。V3 はその延長線上の最後の未実装項 = 経路コミットメント＋修復に全賭けし、失敗時の出口（§6）を先に掘ってある。**
