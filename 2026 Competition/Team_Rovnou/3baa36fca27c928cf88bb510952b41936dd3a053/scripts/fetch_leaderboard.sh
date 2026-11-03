#!/usr/bin/env bash
# Fetch the LoRR leaderboard JSON into the repo root, once per invocation.
#
# Designed to be cron/loop-safe:
#   - ETag is persisted in .leaderboard.etag and sent as If-None-Match, so an
#     unchanged board costs one 304 and never clobbers the file.
#   - Updates are atomic (tmp + mv); a failed or non-200 fetch leaves the last
#     good leaderboard.json untouched.
#   - The previous snapshot is kept as leaderboard_prev.json so a diff of the
#     board is always possible after an update.
#   - Every attempt appends one line to leaderboard_fetch.log (kept <= 500
#     lines).
#
# Usage:
#   scripts/fetch_leaderboard.sh            # fetch/update
#   scripts/fetch_leaderboard.sh --summary  # fetch/update, then print totals

set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
URL='https://www.leagueofrobotrunners.org/api/leader_board?track=undefined&comp_id=69ddc7598fc62aa3a2f634ad'
OUT="$ROOT/leaderboard.json"
PREV="$ROOT/leaderboard_prev.json"
ETAG_FILE="$ROOT/.leaderboard.etag"
LOG="$ROOT/leaderboard_fetch.log"
TMP_BODY="$(mktemp "${TMPDIR:-/tmp}/lorr_lb.XXXXXX")"
TMP_HDR="$(mktemp "${TMPDIR:-/tmp}/lorr_lb_hdr.XXXXXX")"
trap 'rm -f "$TMP_BODY" "$TMP_HDR"' EXIT

log() {
    printf '%s %s\n' "$(date '+%Y-%m-%d %H:%M:%S')" "$*" >> "$LOG"
    tail -n 500 "$LOG" > "$LOG.tmp" && mv "$LOG.tmp" "$LOG"
}

# NOTE: ${arr[@]+...} guard keeps bash 3.2 (macOS default) happy under set -u.
ETAG_ARGS=()
if [[ -s "$ETAG_FILE" && -s "$OUT" ]]; then
    ETAG_ARGS=(-H "If-None-Match: $(cat "$ETAG_FILE")")
fi

HTTP_CODE=$(curl -sS "$URL" \
    -H 'Accept: */*' \
    -H 'Accept-Language: en-US,en;q=0.9,ja-JP;q=0.8,ja;q=0.7' \
    -H 'Referer: https://www.leagueofrobotrunners.org/leaderboard' \
    -H 'User-Agent: Mozilla/5.0 (Macintosh; Intel Mac OS X 10_15_7) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/149.0.0.0 Safari/537.36' \
    ${ETAG_ARGS[@]+"${ETAG_ARGS[@]}"} \
    --max-time 30 --retry 2 --retry-delay 5 \
    -D "$TMP_HDR" -o "$TMP_BODY" -w '%{http_code}' 2>>"$LOG") || {
    log "FETCH-ERROR curl failed (kept last good copy)"
    exit 0
}

case "$HTTP_CODE" in
  200)
    # Sanity: refuse to install a non-JSON body (e.g. an HTML error page).
    if ! python3 -c 'import json,sys; json.load(open(sys.argv[1]))' "$TMP_BODY" 2>>"$LOG"; then
        log "FETCH-ERROR 200 but body is not JSON (kept last good copy)"
        exit 0
    fi
    [[ -s "$OUT" ]] && cp "$OUT" "$PREV"
    mv "$TMP_BODY" "$OUT"
    grep -i '^etag:' "$TMP_HDR" | head -1 | sed 's/^[Ee][Tt][Aa][Gg]: *//' | tr -d '\r' > "$ETAG_FILE"
    log "UPDATED $(wc -c < "$OUT" | tr -d ' ') bytes"
    ;;
  304)
    log "NOT-MODIFIED"
    ;;
  *)
    log "FETCH-ERROR http=$HTTP_CODE (kept last good copy)"
    exit 0
    ;;
esac

# LLM-facing markdown artifact: regenerate when content changed (200) or the
# file is missing; a 304 with an existing file needs no rewrite.
MD="$ROOT/leaderboard_summary.md"
if [[ -s "$OUT" ]] && { [[ "$HTTP_CODE" == "200" ]] || [[ ! -s "$MD" ]]; }; then
    if python3 "$ROOT/scripts/leaderboard_summary.py" "$OUT" --md "$MD" >/dev/null 2>>"$LOG"; then
        log "MD-REGENERATED $MD"
    else
        log "MD-ERROR summary generation failed"
    fi
fi

if [[ "${1:-}" == "--summary" && -s "$OUT" ]]; then
    python3 "$ROOT/scripts/leaderboard_summary.py" "$OUT" || true
fi
exit 0
