#!/bin/bash
# After YOLO training: test the model, retrain if it fails, then suspend.
#
#   ./after_training.sh [--pid PID] [--run NAME] [--rounds N] [--epochs N] [--grace S] [--dry-run]
#
# 1. Waits for the running train.py (or --pid) to exit, keeping the laptop awake.
# 2. Runs check_model.py on weights/aqaba_yolo11s.pt.
# 3. On FAIL: fine-tunes --epochs more (default 10) from the last run's best.pt
#    and checks again, up to --rounds times (default 2).
# 4. Notifies the result, waits --grace seconds (default 120), then suspends.
# The whole log is /tmp/yolo_after_training.log. --dry-run prints the retrain and
# suspend commands instead of running them.
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="${HOME}/.local/share/catswarm/yolo-cuda/bin/python"
RUNS="${HOME}/.local/share/catswarm/yolo_runs"
LOG=/tmp/yolo_after_training.log
PID=""
RUN="aqaba_v3b"
ROUNDS=2
EPOCHS=10
GRACE=120
DRY=0
INNER=0
while [[ $# -gt 0 ]]; do
    case "$1" in
        --pid) PID="$2"; shift 2 ;;
        --run) RUN="$2"; shift 2 ;;
        --rounds) ROUNDS="$2"; shift 2 ;;
        --epochs) EPOCHS="$2"; shift 2 ;;
        --grace) GRACE="$2"; shift 2 ;;
        --dry-run) DRY=1; shift ;;
        --inner) INNER=1; shift ;;
        -h|--help) sed -n 2,13p "$0"; exit 0 ;;
        *) echo "unknown option $1" >&2; exit 1 ;;
    esac
done

log() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$LOG"; }
notify() { DISPLAY="${DISPLAY:-:0}" notify-send -u critical "CatSwarm YOLO" "$1" 2>/dev/null || true; log "$1"; }

if [ "$INNER" = 0 ]; then
    [ -n "$PID" ] || PID="$(pgrep -o -f '^[^ ]*python[0-9.]* ([^ ]*/)?train\.py' || true)"
    if [ -n "$PID" ] && ! kill -0 "$PID" 2>/dev/null; then
        echo "after_training: PID $PID is not running" >&2; exit 1
    fi
    log "after_training: start (training PID ${PID:-none}, run $RUN, rounds $ROUNDS)"
    trap 'log "after_training: stopped; not suspending"; exit 130' INT TERM HUP
    args=(--run "$RUN" --rounds "$ROUNDS" --epochs "$EPOCHS")
    [ -n "$PID" ] && args+=(--pid "$PID")
    [ "$DRY" = 1 ] && args+=(--dry-run)
    inhibit=(systemd-inhibit --what=idle:sleep --who=catswarm-yolo --why="YOLO training and check" --mode=block)
    command -v kde-inhibit >/dev/null && inhibit=(kde-inhibit --power --screenSaver "${inhibit[@]}")
    "${inhibit[@]}" "$0" --inner "${args[@]}"
    status=$?
    if [ "$status" -gt 1 ]; then
        log "after_training: inner step ended unexpectedly ($status); not suspending"
        exit "$status"
    fi
    notify "Suspending in ${GRACE}s. Report: $LOG"
    sleep "$GRACE"
    if [ "$DRY" = 1 ]; then log "dry run: would run systemctl suspend"; else systemctl suspend; fi
    exit 0
fi

# ---- inner: runs under the inhibitors ----
if [ -n "$PID" ]; then
    while kill -0 "$PID" 2>/dev/null; do sleep 15; done
    log "training PID $PID exited"
fi
cd "$HERE" || exit 2

check() {
    "$PY" check_model.py 2>&1 | grep -v "^$" | tee -a "$LOG" | grep -q "^check_model: PASS"
}

if check; then
    notify "YOLO model passed all checks."
    exit 0
fi
for round in $(seq 1 "$ROUNDS"); do
    base="$RUNS/$RUN/weights/best.pt"
    RUN="aqaba_retrain${round}"
    cmd=("$PY" train.py --base "$base" --epochs "$EPOCHS" --name "$RUN")
    notify "Check failed. Retrain round $round/$ROUNDS: ${EPOCHS} epochs from $(basename "$(dirname "$(dirname "$base")")")."
    if [ "$DRY" = 1 ]; then
        log "dry run: would run ${cmd[*]}"
        continue
    fi
    "${cmd[@]}" >> "/tmp/yolo_train_${RUN}.log" 2>&1 || log "train.py exited with an error (see /tmp/yolo_train_${RUN}.log)"
    if check; then
        notify "YOLO model passed all checks after retrain round $round."
        exit 0
    fi
done
notify "YOLO model still FAILS after $ROUNDS retrain rounds. See $LOG."
exit 1
