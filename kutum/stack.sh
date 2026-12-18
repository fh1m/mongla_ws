#!/usr/bin/env bash
# Start, reach and stop the stack on Kutum. env.sh names these for every shell:
#
#   mongla-up [name:=value ...]   start the manager in tmux and open it. Run it
#                                 again, after a dropped tether too, and it
#                                 opens the same session.
#   mongla-down                   stop the manager (it disarms first), close the
#                                 recording and the session
#
# In tmux because everything typed there outlives the cable: a process started
# from a bare ssh session dies when the tether is pulled, and the mission
# countdown refuses to run from one. Cameras and localization start off, so a
# run depends on the board and this machine alone; `vision:=true` adds them.
#
# Windows (prefix is the backtick, kutum/tmux.conf):
#   1 helm   mongla-dash above (the vehicle, the board's lines, the verbs, every
#            node's log with repeats counted), your shell below for verbs and missions
#   2 raw    the manager's own output, all of it, also in manager.log
#   3 bag    a bag of every topic (raw images left out, their JPEG streams kept),
#            zstd-compressed MCAP, in ~/mongla/runs/<time>/ with the
#            mission scorecards and the manager's own board log
#   4 shell  a spare shell
set -euo pipefail

SESSION=mongla
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Everything, by the owner's choice (2026-12-18): a fault is found in the topic nobody
# thought to list. Raw images are the one exclusion; the cameras' JPEG streams stay.
# zstd_fast measured 19 KB/s for all 41 bench topics, half the old uncompressed
# control-only bag (36 KB/s).
BAG_ARGS='--all-topics --include-hidden-topics --exclude-topic-types sensor_msgs/msg/Image --storage-preset-profile zstd_fast'

die() { echo "ERROR: $*" >&2; exit 1; }
# The manager itself: its path as the program or the script a program runs, so a
# shell or an editor that only mentions the path does not count.
manager_pid() { pgrep -f '^([^ ]+ )?[^ ]*/lib/mongla_manager/start( |$)' | head -1 || true; }
in_session() { tmux has-session -t "=$SESSION" 2>/dev/null; }

open_session() {
  [ -t 1 ] || { echo "ok: running. Open it with: mongla-up"; return 0; }
  if [ -n "${TMUX:-}" ]; then tmux switch-client -t "=$SESSION"; else exec tmux attach -t "=$SESSION"; fi
}

# Batighor's Terminal tab: this session in a browser terminal, open to the
# vehicle's network like the rest of Batighor (the owner's call, 2026-12-18:
# Batighor is the inspection front end, used by the team on its own network).
TTYD_PORT=7681
TTYD_PID="$HOME/.cache/mongla/ttyd.pid"
TTYD_THEME='{"background":"#05070c","foreground":"#e4e8ef","cursor":"#22d3c5","selectionBackground":"#2b3448","blue":"#5a8dff","red":"#ff2a14","yellow":"#f88701","cyan":"#22d3c5"}'
terminal_up() {
  command -v ttyd >/dev/null || { echo "WARNING: no ttyd: Batighor's Terminal tab is dark (kutum/setup.sh installs it)"; return 0; }
  [ -f "$TTYD_PID" ] && kill -0 "$(cat "$TTYD_PID")" 2>/dev/null && return 0
  if ss -ltn "sport = :$TTYD_PORT" 2>/dev/null | grep -q LISTEN; then
    echo "WARNING: port $TTYD_PORT is taken (the packaged ttyd.service? sudo systemctl disable --now ttyd): Batighor's Terminal tab is dark"
    return 0
  fi
  mkdir -p "$(dirname "$TTYD_PID")"
  setsid ttyd -p "$TTYD_PORT" -W -t fontSize=14 -t "theme=$TTYD_THEME" -t titleFixed=Kutum \
    tmux attach -t "=$SESSION" >/dev/null 2>&1 < /dev/null &
  echo $! > "$TTYD_PID"
}
terminal_down() {
  [ -f "$TTYD_PID" ] || return 0
  kill "$(cat "$TTYD_PID")" 2>/dev/null || true
  rm -f "$TTYD_PID"
}

up() {
  if [ -n "$(manager_pid)" ]; then
    in_session || die "a manager is already running outside this session (pid $(manager_pid)). Stop it with Ctrl-C where it was started, then run mongla-up again."
    [ $# -eq 0 ] || echo "WARNING: already running; '$*' is ignored. mongla-down first to change it."
    terminal_up
    open_session; return
  fi
  [ -e /dev/srot ] || echo "WARNING: no /dev/srot: the board's USB cable is out or the board has no power."
  in_session && tmux kill-session -t "=$SESSION"
  local dir arg args=""
  dir="$HOME/mongla/runs/$(date +%Y%m%d-%H%M%S)"
  mkdir -p "$dir"
  for arg in vision:=false localization:=false record:=board "$@"; do args+=" $(printf '%q' "$arg")"; done
  local dash op raw bag sh
  dash="$(tmux new-session -d -P -F '#{pane_id}' -s "$SESSION" -n helm -c "$HOME" -x 200 -y 50 -e "MONGLA_RUN_DIR=$dir")"
  tmux source-file "$HERE/tmux.conf"
  tmux move-window -s "$SESSION:0" -t "$SESSION:1" 2>/dev/null || true
  # tee -i: the Ctrl-C that stops the manager must not close its output first,
  # because it is still disarming and saying so.
  raw="$(tmux new-window -d -P -F '#{pane_id}' -t "$SESSION:2" -n raw -c "$HOME")"
  tmux select-pane -t "$raw" -T "manager: every node's output"
  tmux send-keys -t "$raw" "ros2 launch mongla_manager bringup.launch.py$args 2>&1 | tee -i $dir/manager.log" Enter
  tmux select-pane -t "$dash" -T "mongla-dash   q quit  w warnings  p pause  c clear"
  tmux send-keys -t "$dash" "ros2 run mongla_manager dash" Enter
  op="$(tmux split-window -v -l 30% -P -F '#{pane_id}' -t "$dash" -c "$HOME")"
  tmux select-pane -t "$op" -T "operator: verbs and missions"
  tmux send-keys -t "$op" "clear; bash $HERE/stack.sh ready" Enter
  bag="$(tmux new-window -d -P -F '#{pane_id}' -t "$SESSION:3" -n bag -c "$dir")"
  tmux select-pane -t "$bag" -T "bag: $dir"
  tmux send-keys -t "$bag" "ros2 bag record -s mcap $BAG_ARGS -o $dir/bag" Enter
  sh="$(tmux new-window -d -P -F '#{pane_id}' -t "$SESSION:4" -n shell -c "$HOME")"
  tmux select-pane -t "$sh" -T "shell"
  tmux select-window -t "$SESSION:helm"
  tmux select-pane -t "$op"
  terminal_up
  open_session
}

ready() {
  echo "Waiting for the manager and the board ..."
  local s="" t0=$SECONDS
  # In a loop: `topic echo` exits at once while nobody publishes the topic yet.
  until s="$(timeout 10 ros2 topic echo --once /mongla/state 2>/dev/null)" && [ -n "$s" ]; do
    if [ $((SECONDS - t0)) -ge 45 ]; then
      echo "ERROR: no /mongla/state after $((SECONDS - t0)) s. Read window 2 (\` 2)."
      return 1
    fi
    sleep 1
  done
  echo "$s" | grep -E '^(armed|mode|depth|yaw)' | sed 's/^/  /'
  cat <<'TXT'

  ok    ready. From here, in this pane:
    mongla-check                      can it arm?  (read every FAIL)
    mongla arm                        one command;  mongla --help  for all
    mission --list                    the missions
    mission pool_route --dry-run      what it would do, nothing sent
    mission pool_route --countdown 0  run it with the tether on
    mission pool_route                count down, then run

  STOP: Ctrl-C the mission, or  mongla stop  /  mongla surface  /  mongla disarm
  The dashboard is above; every node's raw output is window 2 (` 2).
  Leave it running and close the laptop: ` then d.   Come back: mongla-up
TXT
}

down() {
  local pid i
  pid="$(manager_pid)"
  if [ -n "$pid" ]; then
    in_session || die "the manager (pid $pid) was not started by mongla-up. Ctrl-C it where it runs."
    tmux send-keys -t "=$SESSION:raw" C-c
    for i in $(seq 1 25); do [ -n "$(manager_pid)" ] || break; sleep 1; done
    [ -z "$(manager_pid)" ] || die "the manager is still stopping after ${i} s. Read window 2; nothing was killed."
  fi
  in_session || { echo "ok: nothing is running"; return 0; }
  tmux send-keys -t "=$SESSION:helm.1" q 2>/dev/null || true
  tmux send-keys -t "=$SESSION:bag" C-c 2>/dev/null || true
  sleep 3                                    # the bag writes its index on the way out
  terminal_down
  echo "ok: stopped. The run is in ~/mongla/runs"
  tmux kill-session -t "=$SESSION"
}

case "${1:-}" in
  up) shift; up "$@" ;;
  ready) ready ;;
  down) down ;;
  *) sed -n '2,20p' "$0" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac
