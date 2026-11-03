#!/usr/bin/env bash
#
# Открыть out_*.json в scripts/viewer.html с АВТО-подхватом карты.
#
# Карту viewer.html определяет сам по имени файла (out_<scenario>_NN_...),
# поэтому передаём только json. Сервим КОРЕНЬ репо, чтобы из браузера были
# доступны и out-json (gg_logs/...), и карты (example_problems/.../maps/*.map).
#
# Usage:
#   scripts/view.sh <out.json> [port]
#
# Примеры:
#   scripts/view.sh gg_logs/orz/out/out_orz_01_EPIBTX_d3_CONFIG_ENABLE_CONFIG.json
#   scripts/view.sh gg_logs/fulfill/out/out_fulfill-A_00_EPIBTX_d3_CONFIG_DISABLE_CONFIG.json 8010
#
# Ctrl-C — остановить сервер.

set -euo pipefail

if [ "$#" -lt 1 ]; then
  echo "usage: $0 <out.json> [port]" >&2
  exit 2
fi

OUT="$1"
PORT="${2:-8000}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"

if [ ! -f "$OUT" ]; then
  echo "[view] нет файла: $OUT" >&2
  exit 1
fi

ABS="$(cd "$(dirname "$OUT")" && pwd)/$(basename "$OUT")"
case "$ABS" in
  "$ROOT"/*) REL="${ABS#"$ROOT"/}" ;;
  *)
    echo "[view] $OUT вне репо ($ROOT) — viewer не достанет его по http. Скопируй внутрь репо." >&2
    exit 1
    ;;
esac

# Большие out.json (fulfill/iron: поля errors + plannerPaths раздувают до 500 MB+)
# превышают лимит длины JS-строки браузера (~536 MB, V8/Chrome) → viewer.html не
# может их fetch'нуть ("Unexpected end of JSON input"). Авто-ужимаем до lean-копии
# (ВСЕ агенты + metrics, без errors/plannerPaths). VIEW_NO_LEAN=1 — отключить.
if [ "${VIEW_NO_LEAN:-0}" != "1" ]; then
  SIZE="$(stat -f%z "$ABS" 2>/dev/null || stat -c%s "$ABS" 2>/dev/null || echo 0)"
  if [ "$SIZE" -gt 419430400 ]; then   # > 400 MB
    LEAN="${ABS%.json}.viewer_lean.json"
    echo "[view] $((SIZE / 1024 / 1024)) MB > 400 MB — ужимаю до lean (все агенты + metrics, без errors/plannerPaths)…" >&2
    if python3 "$ROOT/scripts/lean_out_for_viewer.py" "$ABS" "$LEAN"; then
      ABS="$LEAN"
      REL="${ABS#"$ROOT"/}"
      LEAN_SIZE="$(stat -f%z "$ABS" 2>/dev/null || stat -c%s "$ABS" 2>/dev/null || echo 0)"
      echo "[view] lean: $((LEAN_SIZE / 1024 / 1024)) MB → ${REL}" >&2
    else
      echo "[view] lean-ужатие не удалось — сервим оригинал (может не влезть в браузер)" >&2
    fi
  fi
fi

# Свободный порт начиная с $PORT.
while lsof -nP -iTCP:"$PORT" -sTCP:LISTEN >/dev/null 2>&1; do
  PORT=$((PORT + 1))
done

URL="http://localhost:${PORT}/scripts/viewer.html?out=/${REL}"
echo "[view] json:  ${REL}"
echo "[view] карта: определится автоматически по имени файла"
echo "[view] url:   ${URL}"
echo "[view] Ctrl-C — стоп."

( sleep 0.6 && open "$URL" 2>/dev/null || true ) &

exec python3 "$ROOT/scripts/serve_viewer.py" "$PORT" --directory "$ROOT"
