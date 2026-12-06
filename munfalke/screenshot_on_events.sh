#!/bin/bash
# Companion to munfalke_autoflight.py: watches its JSONL log and takes a
# UI-free screenshot (F2 hide, F1 capture, F2 restore) on each interesting
# phase/stage event. Run this ALONGSIDE the flight script, not instead of it.
# Usage: screenshot_on_events.sh <log_file> <window_id> <out_dir>
set -u
LOG="$1"
WIN="$2"
OUT="$3"
# KSP saves F1 screenshots in <KSP>/Screenshots. Override with KSP_DIR=...
KSP_DIR="${KSP_DIR:-$HOME/.local/share/Steam/steamapps/common/Kerbal Space Program}"
SHOT_DIR="$KSP_DIR/Screenshots"
mkdir -p "$OUT"
n=0
# Prefix every filename with the run's own log name so two runs never
# collide/overwrite each other's shots (happened once: a fresh run silently
# replaced an earlier run's kerbinorbit.png because both used the same name).
RUN_PREFIX=$(basename "$LOG" .log)

shoot() {
    label="$1"
    n=$((n + 1))
    xdotool windowactivate "$WIN"
    sleep 0.3
    xdotool key --window "$WIN" F2
    sleep 0.6
    xdotool key --window "$WIN" F1
    sleep 1.0
    xdotool key --window "$WIN" F2
    sleep 0.3
    latest=$(ls -t "$SHOT_DIR"/*.png 2>/dev/null | head -1)
    if [ -n "$latest" ]; then
        cp "$latest" "$OUT/${RUN_PREFIX}-$(printf '%02d' "$n")-${label}.png"
        echo "shot: $label"
    fi
}

tail -n0 -F "$LOG" | while IFS= read -r line; do
    case "$line" in
        *'"event": "phase", "phase": "launch"'*) shoot "launch" ;;
        *'"event": "checkpoint", "name": "'*'KerbinOrbit'*) shoot "kerbin-orbit" ;;
        *'"event": "burn_start"'*'"delta_v": 9'*) shoot "tmi-burn" ;;
        *'"event": "checkpoint", "name": "'*'MunOrbit"'*) shoot "mun-orbit" ;;
        *'"event": "phase", "phase": "land"'*) shoot "pre-landing" ;;
        *'"event": "landed"'*) shoot "mun-landing" ;;
        *'"event": "checkpoint", "name": "'*'MunAscent'*) shoot "mun-ascent" ;;
        *'"event": "checkpoint", "name": "'*'MunDeparture'*) shoot "mun-departure" ;;
        *'"event": "phase", "phase": "reentry"'*) shoot "reentry" ;;
        *'"event": "stage", "old": 1, "new": 0'*) shoot "parachute" ;;
        *'"event": "recovered"'*) shoot "kerbin-landing" ;;
    esac
done
