#!/usr/bin/env bash
# Which of the vehicle's calibration files does this repository not know?
#
#   sha1sum -- *.json | kutum/vehicle_only_calibrations.sh REPO_ROOT
#
# Reads `sha1  name` lines (the vehicle's calibration files) on stdin and
# prints the names whose content is no committed version of any calibration
# file, past or present. deploy.sh refuses while it prints anything, because
# the staged release would replace a fit made on the vehicle.
#
# Any committed version, not only the current one: comparing with the working
# tree alone counted every committed edit to a shipped file (such as recording
# its USB id) as a calibration only the vehicle held, and refused every deploy
# that carried the edit.
set -euo pipefail
repo="${1:?usage: $0 REPO_ROOT < sha1sum-lines}"
cal=src/mongla_vision/config/calibration
known="$(
  { cd "$repo/$cal" && sha1sum -- *.json 2>/dev/null | awk '{print $1}'; } || true
  # A tree that is not a git checkout has no history: only its files count.
  { git -C "$repo" log --all --format= --raw --no-abbrev -- "$cal" 2>/dev/null || true; } \
    | awk '{print $3; print $4}' | { grep -v '^0*$' || true; } | sort -u \
    | while read -r blob; do git -C "$repo" cat-file blob "$blob" | sha1sum | awk '{print $1}'; done
)"
while read -r sha name; do
  [[ -n "$sha" ]] || continue
  grep -qxF "$sha" <<<"$known" || printf '%s ' "$name"
done
