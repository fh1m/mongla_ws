#!/usr/bin/env bash
# Compile the board's control code for the host, as a shared library.
#
# It compiles the firmware checkout in place and copies nothing. If the
# firmware moves, this fails loudly rather than building a stale copy that would
# silently disagree with the board. A bench built from a copy is a bench that
# drifts, and a drifting bench is worse than none.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FW="${SROT_FIRMWARE:-$HERE/../../../../../Mongla_others/srot-control-board}"

if [[ ! -f "$FW/src/control/mixer.cpp" ]]; then
  echo "no firmware checkout at: $FW" >&2
  echo "set SROT_FIRMWARE to the srot-control-board directory" >&2
  exit 2
fi
FW="$(cd "$FW" && pwd)"
echo "firmware: $FW"

# Record WHICH firmware this was built from. A bench that cannot say which
# commit it represents cannot be trusted after the firmware moves.
REV="$(git -C "$FW" rev-parse --short HEAD 2>/dev/null || echo unknown)"
DIRTY=""
git -C "$FW" diff --quiet HEAD -- 2>/dev/null || DIRTY=" (dirty)"
echo "revision: ${REV}${DIRTY}"
# The proposal is staged by the verifier. Include its tree in the binary's
# identity, so a result cannot be attributed to the unpatched base revision.
if [[ -n "$DIRTY" ]] && git -C "$FW" diff --quiet --; then
  TREE="$(git -C "$FW" write-tree)"
  REV="${REV}+tree-${TREE}"
  echo "staged candidate tree: $TREE (proposal, not an upstream commit)"
fi

# CI verifies the base in FIRMWARE_PIN, then the exact candidate patch and
# resulting tree in FIRMWARE_CANDIDATE.json. Local checkouts remain identifiable.
PIN="$(grep -v '^#' "$HERE/FIRMWARE_PIN" | awk '{print $2}')"
FULL="$(git -C "$FW" rev-parse HEAD 2>/dev/null || echo unknown)"
if [[ "$FULL" != "$PIN" || -n "$DIRTY" ]]; then
  echo "WARNING: this checkout is ${REV}${DIRTY}; CI verifies base ${PIN:0:7} plus FIRMWARE_CANDIDATE.json patch/tree" >&2
fi

SRC=(
  "$HERE/bench_api.cpp"
  "$FW/src/control/mixer.cpp"
  "$FW/src/control/thrust_trim.cpp"
  "$FW/src/control/attitude_control.cpp"
  "$FW/src/control/feedforward.cpp"
  "$FW/src/control/depth_control.cpp"
)

# -ffp-contract=off matters: the board is a 32-bit ESP32 without FMA, so letting
# the host fuse multiply-adds would change the last bits of every thrust-curve
# evaluation. The bench is judged against the board to under one DShot count of
# 999; that tolerance does not leave room for a different rounding model.
STAGING="$(mktemp -d "$HERE/.controlbench-build.XXXXXX")"
trap 'rm -rf "$STAGING"' EXIT
g++ -O2 -fPIC -shared -ffp-contract=off \
    "-DBENCH_FIRMWARE_REVISION=\"${REV}${DIRTY}\"" \
    -I"$HERE/shim" -I"$FW/include" -I"$FW/src" \
    "${SRC[@]}" -o "$STAGING/libcontrolbench.so"

# Publish only a successfully linked artifact. Revision is also embedded in
# the library, so a reader cannot pair new metadata with an older loaded .so.
printf '%s\n' "${REV}${DIRTY}" > "$STAGING/.firmware_rev"
mv "$STAGING/libcontrolbench.so" "$HERE/libcontrolbench.so"
mv "$STAGING/.firmware_rev" "$HERE/.firmware_rev"

echo "built: $HERE/libcontrolbench.so"
