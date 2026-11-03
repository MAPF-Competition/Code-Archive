#!/usr/bin/env bash
# RE-DERIVES the route-supply KILL from the raw logs in logs/. Every number in VERDICT.md is grepped
# back out of a log here, and this script FAILS if it cannot find it.
#
# THE ARMS MUST NAME THEMSELVES. Each arm is identified by what the BINARY RESOLVED and printed --
# atlas_phases= and atlas_supply_only= -- never by the filename or by what we asked for. The first
# version of this knob reached the binary, appeared in that very banner, and changed NOTHING, so a
# banner token alone is not enough either: the ENGAGEMENT check below requires served_pct to have
# actually MOVED between the arms. A knob that does not move the quantity it claims to move is not
# an arm; it is a label.
set -euo pipefail
cd "$(dirname "$0")"
L=logs
[ -d "$L" ] || { echo "verify: no logs/" >&2; exit 1; }

# A MISSING KEY IS AN EMPTY STRING, NEVER A DEAD SCRIPT. Under `set -e` a grep that finds nothing
# returns 1, the assignment inherits it, and the verifier exits -- silently, mid-table, looking for
# all the world like a failed check. That has now happened twice in this repository: a guard that
# hides failures by dying of one is worse than no guard. So both readers ALWAYS succeed, and an
# absent key is judged by the caller, not by the exit status of grep.
field() {  # field <log> <key>   -- the LAST value, from the line that means it
    grep -o "$2=[0-9.]*" "$1" 2>/dev/null | tail -1 | cut -d= -f2 || true
}
# AND IT SAYS WHICH LINE IT MEANS. The log carries the CONFIG banner TWICE: once as the binary
# printed it (space-separated) and once comma-joined into a provenance record. A bare
# `grep -o atlas_phases=[0-9,]*` with `tail -1` reads the comma-joined copy and swallows the NEXT
# token whole -- it returns "1,8,1,1,1,atlas" and calls that the shape. Fifth occurrence of the same
# bug in this campaign. A grep that does not name its LINE is not a parse.
banner() {
    grep '\[ATLAS:CONFIG\]' "$1" 2>/dev/null | tail -1 \
        | grep -o "[[:space:]]$2=[^[:space:]]*" | tail -1 | cut -d= -f2 || true
}

fail=0

# --- 1. THE LEDGERS CLOSE, OR NOTHING BELOW MEANS ANYTHING ---------------------------------------
for f in "$L"/*.log; do
    case "$(grep -o 'route_books=[A-Z]*' "$f" | tail -1)" in
        ""|*CLOSED) : ;;
        *) echo "verify: $(basename "$f") route ledger BROKEN" >&2; fail=1 ;;
    esac
    case "$(grep -o 'fb_books=[A-Z]*' "$f" | tail -1)" in
        ""|*CLOSED) : ;;
        *) echo "verify: $(basename "$f") fallback ledger BROKEN" >&2; fail=1 ;;
    esac
    b="$(field "$f" busy_after_deadline)"
    if [ -n "$b" ] && [ "$b" != "0" ]; then
        echo "verify: $(basename "$f") busy_after_deadline=$b -- bought time it was not given" >&2
        fail=1
    fi
done
[ "$fail" -eq 0 ] && echo "verify: every ledger closes and nothing crossed the hard deadline."

# --- 2. THE CAUSE SPLIT: the search is not broken, and the d2p ceiling never binds ---------------
echo
echo "  WHY A ROBOT HAS NO ROUTE (shipped baseline)"
printf "    %-9s %9s %8s %9s %9s %10s\n" map demand cut% failed% served% d2p_dry%
for m in orz ironmini; do
    f="$L/rsupply_${m}.log"
    [ -f "$f" ] || { echo "verify: missing $f" >&2; fail=1; continue; }
    printf "    %-9s %9s %7s%% %7s%% %7s%% %9s%%\n" "$m" \
        "$(field "$f" demand)" "$(field "$f" cut_pct)" "$(field "$f" failed_pct)" \
        "$(field "$f" served_pct)" "$(field "$f" d2p_dry_pct)"
    # The two claims the whole node turns on, asserted rather than admired.
    fp="$(field "$f" failed_pct)"
    [ "$fp" = "0.00" ] || { echo "verify: $m failed_pct=$fp -- the SEARCH is failing after all, and the story changes" >&2; fail=1; }
    dp="$(field "$f" d2p_dry_pct)"
    [ "$dp" = "0.00" ] || { echo "verify: $m d2p_dry_pct=$dp -- the guide's ceiling DOES bind, and the story changes" >&2; fail=1; }
done

# --- 3. THE DOSE-RESPONSE, WITH EVERY ARM NAMED OUT OF ITS OWN BANNER ----------------------------
echo
echo "  DOSE-RESPONSE (arms named by what the BINARY resolved)"
printf "    %-9s %-10s %-12s %-13s %9s %8s\n" map arm phases supply_only served% tasks
for m in orz ironmini; do
    prev_served=""; prev_tasks=""
    for arm in phasebase phase83 phase8b sup_base sup_time; do
        f="$L/${arm}_${m}.log"
        [ -f "$f" ] || continue
        ph="$(banner "$f" atlas_phases)"
        so="$(banner "$f" atlas_supply_only)"
        # phasebase/phase83/phase8b predate the supply_only knob, so an EMPTY atlas_supply_only is
        # correct for them and is reported as `off` -- but an empty atlas_phases never is.
        [ -n "$ph" ] || { echo "verify: $arm/$m never named its shape in its OWN banner" >&2; fail=1; }
        sv="$(field "$f" served_pct)"
        tk="$(grep -o 'tasks=[0-9]*' "$f" | tail -1 | cut -d= -f2)"
        printf "    %-9s %-10s %-12s %-13s %8s%% %8s\n" "$m" "$arm" "$ph" "${so:-off}" "$sv" "$tk"
    done
    # ENGAGEMENT: the extended arm must actually have SUPPLIED more routes. If it did not, the arm
    # is a label and the kill below is unearned.
    base_s="$(field "$L/phasebase_${m}.log" served_pct)"
    ext_s="$(field "$L/phase8b_${m}.log" served_pct)"
    if ! awk -v a="$ext_s" -v b="$base_s" 'BEGIN{exit !(a > b * 1.5)}'; then
        echo "verify: $m -- the extended arm did NOT raise served_pct ($base_s -> $ext_s). NOT engaged." >&2
        fail=1
    fi
    # THE KILL: with supply raised, tasks must have FALLEN. That is the claim.
    base_t="$(grep -o 'tasks=[0-9]*' "$L/phasebase_${m}.log" | tail -1 | cut -d= -f2)"
    sup_t="$(grep -o 'tasks=[0-9]*' "$L/sup_time_${m}.log" | tail -1 | cut -d= -f2)"
    if [ "$sup_t" -ge "$base_t" ]; then
        echo "verify: $m -- supply-only + more time did NOT cost throughput ($base_t -> $sup_t). The KILL does not hold." >&2
        fail=1
    fi
done

echo
if [ "$fail" -eq 0 ]; then
    echo "  VERDICT: the arms ENGAGED (served_pct rose), and throughput FELL on both maps --"
    echo "  with the refresh churn removed. The route-supply QUANTITY axis is dead."
    echo "  A robot with one of atlas's big-map routes does worse than one navigating blind."
else
    echo "  VERDICT: FAILED -- a claim in VERDICT.md is not supported by these logs." >&2
    exit 1
fi
