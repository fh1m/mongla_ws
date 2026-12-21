# shellcheck shell=bash disable=SC1090
# Kutum's shell environment: ROS 2 Jazzy, the deployed workspace, and the few
# variables the stack reads. Sourced from ~/.zshrc and ~/.bashrc (kutum/setup.sh
# adds the line), so every terminal on the vehicle is the same terminal.
#
#   source ~/arati_ws/kutum/env.sh
#
# Works in zsh and bash. The login shell on the vehicle is zsh, and ROS ships a
# setup file per shell: sourcing setup.bash from zsh half-works and fails later.

if [ -n "${ZSH_VERSION:-}" ]; then _kutum_sh=zsh; else _kutum_sh=bash; fi

# A release's setup files record its real path, so a shell opened before a
# deploy keeps the old release ahead of the new one even after this file is
# sourced again, and everything launched from it runs the old code (B-153).
# Drop every entry that points into the workspace before adding the active one.
for _kutum_v in PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH PATH; do
  eval "_kutum_p=\${$_kutum_v:-}"
  [ -n "$_kutum_p" ] || continue
  _kutum_p="$(printf '%s' "$_kutum_p" | tr ':' '\n' | grep -vE '/(arati/releases|arati_ws)/' | paste -sd: -)"
  eval "export $_kutum_v=\$_kutum_p"
done
unset _kutum_v _kutum_p

source "/opt/ros/jazzy/setup.$_kutum_sh"
[ -f ~/arati_ws/install/setup.$_kutum_sh ] && source ~/arati_ws/install/setup.$_kutum_sh
unset _kutum_sh

# XFeat's HEF and ONNX live outside the workspace, so a clean build cannot
# delete them. Read by detection/yolo.py and lock_setup.py.
export ARATI_HEF_DIR=~/hailo_models

# HailoRT writes hailort.log into whatever directory a process starts in, which
# left copies in $HOME and in the workspace. One place instead.
export HAILORT_LOGGER_PATH=~/.hailo/hailort

# Where the HailoRT service listens (kutum/system/systemd/hailort.service). The
# library reads it once, when it loads.
export HAILORT_SERVICE_ADDRESS=unix:///run/hailo/hailort_uds.sock

# Short names for the pool deck. Each is the long command, nothing more.
arati()       { ros2 run arati_planner arati "$@"; }
mission()      { ros2 run arati_planner mission "$@"; }
arati-up()    { bash ~/arati_ws/kutum/stack.sh up "$@"; }
arati-down()  { bash ~/arati_ws/kutum/stack.sh down; }
# down then up: the manager disarms on the way down, and a new run folder opens.
arati-restart() { bash ~/arati_ws/kutum/stack.sh down && bash ~/arati_ws/kutum/stack.sh up "$@"; }
arati-check() { ros2 run arati_manager bringup_check "$@"; }
arati-board() { ros2 run arati_manager connect --watch "$@"; }
# The newest run folder (arati-up opens one per start), and what is in each.
arati-run()   { ls -d ~/arati/runs/*/ 2>/dev/null | tail -1; }
arati-runs()  { du -sh ~/arati/runs/*/ 2>/dev/null | tail -"${1:-10}"; echo "$(df -h ~ | awk 'NR==2{print $4}') free"; }
arati-log()   { less -R +F "$(arati-run)manager.log"; }
arati-bb()    { python3 ~/arati_ws/tools/pool/blackbox.py "$@"; }
arati-help() {
  cat <<'HELP'
  arati-up [name:=value]   start the stack in tmux, recording; again = reopen
  arati-down               stop it (the manager disarms first)
  arati-restart            both, into a new run folder
  arati-check              can it arm: every subsystem graded
  arati-board              everything the board sends, live (Ctrl-C ends)
  arati <verb> [field=v]   one verb: arati arm, arati set_depth depth=0.3
  mission --list | NAME     the missions; run one (--dry-run, --countdown 0, --blackbox)
  arati-run / arati-runs  the newest run folder / every run with its size, and free space
  arati-log                follow the newest run's manager.log (Ctrl-C, then q)
  arati-bb [show latest]   blackbox runs / one run's verdict and timeline
  tmux: ` 1..4 windows  ` C check  ` B board  ` M missions  ` h keys  ` d leave
HELP
}
