#!/bin/bash
# Keep the laptop awake while YOLO training runs, then suspend it.
#
#   ./stay_awake_until_done.sh [--pid PID] [--grace SECONDS] [--dry-run]
#
# Without --pid it waits for the oldest running `train.py`. When that process
# exits, it shows a notification, waits --grace seconds (default 120), then
# suspends. Press Ctrl+C during the grace period to cancel the suspend.
# --dry-run prints instead of suspending.
#
# Closing the lid still suspends: KDE PowerDevil handles the lid itself.
set -euo pipefail

PID=""
GRACE=120
DRY=0
while [[ $# -gt 0 ]]; do
    case "$1" in
        --pid) PID="$2"; shift 2 ;;
        --grace) GRACE="$2"; shift 2 ;;
        --dry-run) DRY=1; shift ;;
        -h|--help) sed -n 2,12p "$0"; exit 0 ;;
        --wait-inner) shift; PID="$1"; shift; exec bash -c "while kill -0 $PID 2>/dev/null; do sleep 15; done" ;;
        *) echo "unknown option $1" >&2; exit 1 ;;
    esac
done

if [ -z "$PID" ]; then
    PID="$(pgrep -o -f '^[^ ]*python[0-9.]* ([^ ]*/)?train\.py' || true)"
fi
if [ -z "$PID" ] || ! kill -0 "$PID" 2>/dev/null; then
    echo "stay_awake: no running train.py (use --pid)" >&2
    exit 1
fi

notify() { DISPLAY="${DISPLAY:-:0}" notify-send -u critical "CatSwarm YOLO" "$1" 2>/dev/null || true; echo "stay_awake: $1"; }

echo "stay_awake: keeping awake while PID $PID runs ($(ps -o args= -p "$PID" | cut -c1-80))"
# KDE honours its own inhibitor; systemd-inhibit covers logind-driven idle/sleep.
inhibit=(systemd-inhibit --what=idle:sleep --who=catswarm-yolo --why="YOLO training" --mode=block)
command -v kde-inhibit >/dev/null && inhibit=(kde-inhibit --power --screenSaver "${inhibit[@]}")
trap 'echo "stay_awake: stopped; not suspending"; exit 130' INT TERM HUP
"${inhibit[@]}" "$0" --wait-inner "$PID" || true
if kill -0 "$PID" 2>/dev/null; then
    echo "stay_awake: wait ended but PID $PID is still running; not suspending" >&2
    exit 1
fi

notify "Training finished. Suspending in ${GRACE}s (Ctrl+C in the terminal to cancel)."
sleep "$GRACE"
if [ "$DRY" = 1 ]; then
    echo "stay_awake: dry run, would run: systemctl suspend"
else
    systemctl suspend
fi
