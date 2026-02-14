#!/usr/bin/env bash
set -euo pipefail

# Usage:
#   ./train_from_records.sh [records_dir]
#
# Optional env vars:
#   PYTHON=python3
#   WINDOW=0.18
#   CTRL_LAG=0.05
#   FEATURE_MODE=auto      # auto | scan | prev | join
#   PREV_COUNT=2           # used in prev mode
#   EPOCHS=30
#   OUT_STEER=ai_out_s1
#   OUT_DUAL=ai_out_s2
#   DATASET_NAME=train_join.jsonl
#   VENV_ACTIVATE=.venv/bin/activate

RECORDS_DIR="${1:-records2}"
PYTHON="${PYTHON:-python3}"
WINDOW="${WINDOW:-0.18}"
CTRL_LAG="${CTRL_LAG:-0.05}"
FEATURE_MODE="${FEATURE_MODE:-join}"
PREV_COUNT="${PREV_COUNT:-2}"
EPOCHS="${EPOCHS:-30}"
OUT_STEER="${OUT_STEER:-ai_out_s1}"
OUT_DUAL="${OUT_DUAL:-ai_out_s2}"
DATASET_NAME="${DATASET_NAME:-train_join.jsonl}"
VENV_ACTIVATE="${VENV_ACTIVATE:-.venv/bin/activate}"
DATASET_PATH="${DATASET_NAME}"

if [[ -f "$VENV_ACTIVATE" ]]; then
  # shellcheck source=/dev/null
  . "$VENV_ACTIVATE"
fi

if [[ ! -d "$RECORDS_DIR" ]]; then
  echo "records dir not found: $RECORDS_DIR" >&2
  exit 1
fi

shopt -s nullglob
lidar_files=("$RECORDS_DIR"/*.lidar.jsonl)
if [[ ${#lidar_files[@]} -eq 0 ]]; then
  echo "no lidar logs found in: $RECORDS_DIR" >&2
  exit 1
fi

join_files=()
for lidar in "${lidar_files[@]}"; do
  stem="${lidar%.lidar.jsonl}"
  imu="${stem}.imu.jsonl"
  ctrl="${stem}.ctrl.jsonl"
  join="${stem}.join.jsonl"

  if [[ ! -f "$imu" || ! -f "$ctrl" ]]; then
    echo "skip: missing pair for $(basename "$stem")" >&2
    continue
  fi

  echo "join: $(basename "$stem")"
  "$PYTHON" -m tools.join_logs "$lidar" "$imu" "$ctrl" --window "$WINDOW" --ctrl-lag "$CTRL_LAG" --out "$join"
  join_files+=("$join")
done

if [[ ${#join_files[@]} -eq 0 ]]; then
  echo "no joined logs produced" >&2
  exit 1
fi

echo "merge -> $DATASET_PATH"
cat "${join_files[@]}" > "$DATASET_PATH"

echo "dataset report"
"$PYTHON" -m tools.dataset_report "$DATASET_PATH"

echo "train steer-only -> $OUT_STEER"
"$PYTHON" -m ai.train "$DATASET_PATH" --out "$OUT_STEER" --out-dim 1 --epochs "$EPOCHS" --feature-mode "$FEATURE_MODE" --prev-count "$PREV_COUNT"

echo "train steer+throttle -> $OUT_DUAL"
"$PYTHON" -m ai.train "$DATASET_PATH" --out "$OUT_DUAL" --out-dim 2 --epochs "$EPOCHS" --feature-mode "$FEATURE_MODE" --prev-count "$PREV_COUNT"

echo "done"
