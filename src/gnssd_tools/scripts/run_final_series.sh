#!/usr/bin/env bash

REPO=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)  # фінальна серія: усі сценарії й seed
cd "$REPO" || exit 1  # запуск у tmux: tmux new -s series, потім цей скрипт

if [ -z "${GNSSD_SERIES_INHIBITED:-}" ]; then
  export GNSSD_SERIES_INHIBITED=1  # перезапуск під systemd-inhibit,
  exec systemd-inhibit --what=sleep:idle:handle-lid-switch \
    --why="gnss-denied-nav final series" "$0" "$@"  # щоб ноутбук не заснув
fi

BATCH=src/gnssd_tools/scripts/run_batch.sh  # пропускає запуски, уже завершені на цьому коміті,
ROOM_MAP=final_room_s1  # тож після переривання скрипт просто запускають знову
WAREHOUSE_MAP=final_wh_s1
ROOM_DROPOUT='scan_dropout:=[[140,200]]'        # 60 с на 2-му колі
WAREHOUSE_DROPOUT='scan_dropout:=[[285,405]]'   # 120 с

run() {  # зупинка на першому невдалому запуску: спершу з'ясувати причину
  echo "##### $(date '+%F %T')  $*"
  "$BATCH" "$@" || { echo "##### series stopped: run failed ($*)"; exit 1; }
}

need_map() {  # запуски зі збереженням карт (seed 1) ідуть перед локалізацією
  if [ ! -f "maps/$1.posegraph" ] || [ ! -f "maps/$1.data" ]; then
    echo "##### series stopped: map $1 is missing (its mapping run did not save it)"
    exit 1
  fi
}

run room room_loop 2 1 1 save_map_as:=$ROOM_MAP  # кімната
run room room_loop 2 2 15
need_map $ROOM_MAP
run room room_loc 2 1 5 slam_mode:=localization slam_map:=$ROOM_MAP
run room room_dropout 2 1 10 "$ROOM_DROPOUT"
run room room_long 10 1 5

run warehouse warehouse_loop 1 1 1 save_map_as:=$WAREHOUSE_MAP  # склад
run warehouse warehouse_loop 1 2 15
need_map $WAREHOUSE_MAP
run warehouse warehouse_loc 1 1 5 slam_mode:=localization slam_map:=$WAREHOUSE_MAP
run warehouse warehouse_dropout 1 1 10 "$WAREHOUSE_DROPOUT" checkpoint_on_scan_lost:=true
run warehouse warehouse_recovery 1 1 5 "$WAREHOUSE_DROPOUT" checkpoint_on_scan_lost:=true \
  operator_recovery:=true operator_mode:=mapping

echo "##### $(date '+%F %T')  series complete"
