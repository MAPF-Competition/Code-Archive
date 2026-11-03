# Guidance Parameter Optimizer 実行手順

## 前提条件

- Ubuntu 20.04+ (Docker不要、ネイティブビルド推奨)
- CMake 3.16+, GCC/G++, Boost
- Python 3.8+

## 1. リポジトリ取得

```bash
git clone https://github.com/MAPF-COMPETITION-REPOS/LORR26_ekusiadadus.git
cd LORR26_ekusiadadus
git checkout main
```

## 2. 依存パッケージ

```bash
# C++ ビルド依存
sudo apt install -y cmake build-essential libboost-all-dev

# Python 依存
pip install optuna
```

## 3. C++ ビルド

```bash
./compile.sh
# build/lifelong が生成されることを確認
ls -la build/lifelong
```

Docker環境の場合:
```bash
docker run --rm -v "$(pwd):/MAPF/codes" -w /MAPF/codes \
  pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel \
  bash -c "apt-get update && apt-get install -y cmake build-essential libboost-all-dev && \
           mkdir -p docker-build && \
           cmake -B docker-build ./ -DPYTHON=false -DCMAKE_BUILD_TYPE=Release && \
           make -C docker-build -j$(nproc)"
# この場合 --binary ./docker-build/lifelong を使用
```

## 4. 最適化実行

### 4a. 基本実行（推奨: まず少ない trials で動作確認）

```bash
python tools/guidance/optimize_globals.py \
  --binary ./build/lifelong \
  --problems \
    example_problems/random.domain/random_32_32_20_100.json \
    example_problems/warehouse.domain/warehouse_small_200.json \
  --ticks 1000 \
  --n-trials 5 \
  --output guidance_assets/test_run.json
```

所要時間: 5 trials × 2 maps × ~100s = ~17分

### 4b. 本番実行

```bash
python tools/guidance/optimize_globals.py \
  --binary ./build/lifelong \
  --problems \
    example_problems/random.domain/random_32_32_20_100.json \
    example_problems/warehouse.domain/warehouse_small_200.json \
  --ticks 1000 \
  --n-trials 50 \
  --output guidance_assets/optimized_globals.json
```

所要時間: 50 trials × 2 maps × ~100s = ~2.8時間

### 4c. フルスイート実行（大型マップ含む）

```bash
python tools/guidance/optimize_globals.py \
  --binary ./build/lifelong \
  --problems \
    example_problems/random.domain/random_32_32_20_100.json \
    example_problems/warehouse.domain/warehouse_small_200.json \
    example_problems/city.domain/paris_1_256_250.json \
    example_problems/game.domain/brc202d_500.json \
  --ticks 1000 \
  --n-trials 100 \
  --timeout 600 \
  --output guidance_assets/optimized_full.json
```

所要時間: 100 trials × 4 maps × ~200s = ~22時間

### 4d. バックグラウンド実行

```bash
nohup python tools/guidance/optimize_globals.py \
  --binary ./build/lifelong \
  --problems \
    example_problems/random.domain/random_32_32_20_100.json \
    example_problems/warehouse.domain/warehouse_small_200.json \
  --ticks 1000 \
  --n-trials 50 \
  --output guidance_assets/optimized_globals.json \
  > optuna_log.txt 2>&1 &

# 進捗確認
tail -f optuna_log.txt
```

## 5. 出力ファイル

最適化完了後、`guidance_assets/optimized_globals.json` が生成されます:

```json
{
  "version": 1,
  "map_name": "optimized_global",
  "map_fingerprint": "",
  "grid_rows": 6,
  "grid_cols": 6,
  "pickup_region_bias": [0.0, ...],
  "delivery_region_bias": [0.0, ...],
  "lambda_region_bias": 0.0,
  "lambda_live_goal_density": 1.5,
  "congestion_radius": 5,
  "congestion_penalty": 4,
  "bottleneck_penalty": 2,
  "degree1_bottleneck_weight": 3.0,
  "degree2_bottleneck_weight": 1.0
}
```

## 6. アセットの適用

最適化されたアセットをマップごとにコピー:

```bash
mkdir -p guidance_assets

# 全マップ共通の場合
for map in random_32_32_20_100 warehouse_small_200 paris_1_256_250 brc202d_500 sortation_large_2000 warehouse_large_5000; do
  cp guidance_assets/optimized_globals.json "guidance_assets/${map}.json"
done
```

> **重要**: アセットの `map_fingerprint` が空（""）の場合、任意のマップにマッチします。
> マップ固有のアセットを作る場合は、fingerprintを設定してください。

## 7. 検証

アセット適用後にベンチマーク:

```bash
# ローカルビルドの場合
./build/lifelong \
  --inputFile example_problems/random.domain/random_32_32_20_100.json \
  -o results/latest/verify.json -s 1000 -c 3

python3 -c "import json; d=json.load(open('results/latest/verify.json')); print('tasks:', d['numTaskFinished'])"
```

stderr に `[GuidanceAsset] loaded: ...` が表示されればアセットがロードされています。

## 8. トラブルシューティング

| 問題 | 対処 |
|---|---|
| `binary not found` | `./compile.sh` を再実行 |
| `optuna not installed` | `pip install optuna` |
| タイムアウト | `--timeout 600` に増やす |
| OOM (大型マップ) | 大型マップを `--problems` から外す |
| 結果が悪い | `--n-trials` を増やす (100+) |

## 9. 注意事項

- 最適化は**開発時のみ**実行。30分の前処理では実行しない
- 評価サーバーのインスタンスは非公開。過学習に注意
- 改善が不安定な場合、手チューニングのデフォルト値を維持する（§23 Go/No-Go）
- アセットファイルは必ずリポジトリにコミットしてsubmitに含める
