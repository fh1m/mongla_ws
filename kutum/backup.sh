#!/usr/bin/env bash
# Copy what lives only on Kutum to the dev box, so a dead SD card costs a
# morning instead of a model.
#
#   kutum/backup.sh fh1m@kutum.local              # the irreplaceable set
#   kutum/backup.sh fh1m@kutum.local --runs       # ... and every run and capture
#   KUTUM_BACKUP=/elsewhere kutum/backup.sh ...    # default ~/kutum-backup/<host>
#
# The repo rebuilds everything else: kutum/setup.sh the machine, deploy.sh the
# workspace. What it cannot rebuild is what was made ON the vehicle:
#
#   ~/hailo_models   compiled XFeat artifacts. On 2026-11-07 these existed
#                    nowhere but the vehicle.
#   ~/mongla/deck    the deck: bringup.yaml and the venue course files
#                    (~/.mongla links to it; a link copies as a link, so the folder is named)
#   ~/mongla/datasheets  vendor manuals sent on request (not published, not in git)
#   ~/mongla/params  the board's parameter snapshots: after a water day the board
#                    and this folder are the only copies of what was tuned
#   ~/mongla/esc-backup, ~/mongla/firmware-flash  the ESC settings read off the
#                    vehicle and the firmware images it was flashed with
#   ~/calib_*        the calibration captures the guide resumes from
#   ~/hailort_src, ~/hailort_drivers, ~/hailo_dkms
#                    HailoRT 4.24 and its PCIe driver, built from source. The
#                    Hailo-8 track is frozen on 4.x and setup.sh clones a tag
#                    from GitHub; a deleted tag would strand a driver rebuild
#                    after a kernel update. Build trees are left behind: they
#                    are the rebuild's output, not its input.
#
# --runs adds ~/mongla/runs (every stack run: the board's tlog, bags, scorecards;
# stack.sh writes there), the older ~/mongla_runs and ~/data (clips; gigabytes).
#
# Pull-only and additive: it never deletes on either side, so a backup taken
# from a half-wiped machine cannot erase the good copy.
set -euo pipefail

TARGET="${1:?usage: $0 user@host [--runs]}"
host="${TARGET#*@}"; host="${host%%.*}"
DEST="${KUTUM_BACKUP:-$HOME/kutum-backup}/$host"
mkdir -p "$DEST"

what=(hailo_models mongla/deck mongla/datasheets mongla/params mongla/esc-backup
      mongla/firmware-flash 'calib_*' hailort_src hailort_drivers hailo_dkms)
[ "${2:-}" = "--runs" ] && what+=(mongla/runs mongla_runs data)

copied=0
for w in "${what[@]}"; do
  # A glob is expanded on the vehicle; a name that is absent there is skipped.
  # Test missing paths remotely without hiding transport/authentication errors.
  if ! sources=$(ssh -o BatchMode=yes "$TARGET" \
      "cd ~ && for item in $w; do if [ -e \"\$item\" ]; then printf '%s\\n' \"\$item\"; fi; done"); then
    echo "Backup failed while listing $w on $TARGET; no success stamp written" >&2
    exit 1
  fi
  while IFS= read -r src; do
    [[ -n "$src" ]] || continue
    # -R keeps ~/mongla/deck at <backup>/mongla/deck, so a restore puts it back
    # where the stack reads it (#506). The path is relative to the login's home:
    # --protect-args sends it past the remote shell, so a "~" in it would be a
    # folder literally named ~ (rsync exit 23, measured on Kutum 2026-12-02).
    rsync -aR --protect-args --info=stats0 --exclude '/*/build*/' "$TARGET:$src" "$DEST/"
    copied=$((copied + 1))
    echo "  ok   ~/$src -> $DEST/$src ($(du -sh "$DEST/$src" | cut -f1))"
  done <<< "$sources"
done
if (( copied == 0 )); then
  echo "Backup copied no source paths; no success stamp written" >&2
  exit 1
fi
date -u +%FT%TZ > "$DEST/.backed-up"
echo "Backed up to $DEST"
