#!/usr/bin/env bash
# shellcheck disable=SC1091,SC2086

if [ $# -lt 5 ]; then  # той самий сценарій для діапазону seed, один записаний запуск на seed
  echo "Usage: $0 <world> <scenario> <laps> <seed_from> <seed_to> [extra launch args]"
  exit 1
fi

WORLD=$1  # приклад: src/gnssd_tools/scripts/run_batch.sh room room_loop 2 1 3
SCENARIO=$2
LAPS=$3
SEED_FROM=$4
SEED_TO=$5
shift 5
EXTRA_ARGS="$*"

REPO=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
cd "$REPO" || exit 1
source /opt/ros/humble/setup.bash
source install/setup.bash
set -u  # невизначені змінні = помилка; лише після source (setup.bash ROS не працює з -u)
set -f  # без glob: аргументи на зразок scan_dropout:=[[140,200]] мають дійти до launch без змін

INDEX=bags/index.csv  # рядок на запуск: bag,world,scenario,laps,seed,commit,duration_s,extra_args
LOG_DIR=bags/logs  # вивід launch кожного запуску зберігається тут
mkdir -p "$LOG_DIR"
if [ ! -f "$INDEX" ]; then
  echo "bag,world,scenario,laps,seed,commit,duration_s,extra_args" > "$INDEX"
fi

case "$WORLD" in  # ліміт часу запуску: коло = довжина / 0.2 м/с, плюс запас на старт і зупинку
  room) LAP_SECONDS=150 ;;  # 21.5 м -> ~107 с
  warehouse) LAP_SECONDS=1100 ;;  # 178.6 м -> ~900 с
  *) echo "Unknown world '$WORLD' (room or warehouse)"; exit 1 ;;
esac
TIMEOUT=$((LAPS * LAP_SECONDS + 180))
HEAD_COMMIT=$(git rev-parse HEAD)

completed_run() {  # запис завершеного запуску цього сценарію/seed на поточному коміті (або порожньо)
  python3 - "$INDEX" "$SCENARIO" "$LAPS" "$1" "$HEAD_COMMIT" "$EXTRA_ARGS" <<'PYTHON'
import csv, os, sys
index, scenario, laps, seed, commit, extra = sys.argv[1:7]
for row in csv.DictReader(open(index)):
    if (row['scenario'], row['laps'], row['seed'], row['commit'], row['extra_args']) != \
            (scenario, laps, seed, commit, extra):
        continue
    folder = os.path.join('bags', row['bag'])
    if all(os.path.isfile(os.path.join(folder, f)) for f in ('metadata.yaml', 'run_info.yaml')):
        print(row['bag'])
        break
PYTHON
}

for SEED in $(seq "$SEED_FROM" "$SEED_TO"); do
  DONE=$(completed_run "$SEED")  # відновлення: є metadata.yaml і run_info.yaml = пропуск
  if [ -n "$DONE" ]; then
    echo "=== $WORLD / $SCENARIO, seed $SEED: already done ($DONE), skipped"
    continue
  fi
  echo "=== $WORLD / $SCENARIO, laps $LAPS, seed $SEED, $(date +%T)"

  NODES=$(ros2 node list --no-daemon --spin-time 3 2>/dev/null)  # залишковий вузол псує запис
  if [ -n "$NODES" ]; then
    echo "ABORT: ROS nodes are still running:"
    echo "$NODES"
    exit 1
  fi

  LOG="$LOG_DIR/${SCENARIO}_seed${SEED}_$(date +%Y%m%d_%H%M%S).log"
  timeout "$TIMEOUT" ros2 launch gnssd_bringup run.launch.py \
    world:="$WORLD" scenario:="$SCENARIO" seed:="$SEED" laps:="$LAPS" $EXTRA_ARGS > "$LOG" 2>&1
  STATUS=$?  # run.launch.py сам відмовляє при незакомічених змінах (без allow_dirty:=true)

  BAG=$(grep -oE 'Recording to [^ ]+' "$LOG" | head -1 | cut -d' ' -f3)
  if [ $STATUS -ne 0 ] || [ -z "$BAG" ] || ! grep -q 'Route finished' "$LOG"; then
    echo "ABORT: run failed (exit $STATUS), see $LOG"
    grep -E 'ERROR|refusing' "$LOG" | head -5
    exit 1
  fi
  grep -E 'Route finished' "$LOG" | sed 's/.*\] //'

  COMMIT=$(grep -E '^git_commit:' "$BAG/run_info.yaml" | awk '{print $2}')
  DURATION_NS=$(grep -m1 -A1 -E '^  duration:' "$BAG/metadata.yaml" | grep -oE '[0-9]+' | tail -1)
  DURATION=$(awk "BEGIN {printf \"%.1f\", $DURATION_NS / 1e9}")  # extra_args нижче в лапках: є коми
  echo "$(basename "$BAG"),$WORLD,$SCENARIO,$LAPS,$SEED,$COMMIT,$DURATION,\"${EXTRA_ARGS//\"/\"\"}\"" >> "$INDEX"

  sleep 5  # дати процесам цього запуску зникнути перед перевіркою вузлів
done

echo "=== batch done, index: $INDEX"
