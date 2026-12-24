# The data library: every pool since 2023, and how to reach it

Four seasons of real pool footage, the frames pulled from it, the boxes people drew, and the
detectors trained on them, sorted by year. It is on the storage machine, not the development
box, since 2026-12-24.

**Look here before recording or labelling anything again.** Most of it was scattered over two old
backups and a pendrive, and nobody had a list.

| year | where | films | minutes | pictures | with labels | trained models |
|---|---|---|---|---|---|---|
| 2023 | RoboSub, and three practice sets | 0 | 0 | 5,237 | 5,126 | 15 |
| 2024 | green-water practice in June, and the KIB and Gulistan pools | 27 | 118 | 37,459 | 3,596 | 33 |
| 2025 | practice from February to June, RoboSub in August | 70 | 362 | 49,335 | 18,162 | 221 |
| 2026 | practice in June and July, RoboSub, Arati's first swims in December | 22 | 67 | 2,063 | 1,973 | 23 |

Pictures and labels count files, and people copied sets, so some frames are counted more than once.

The footage and labels up to September 2026 are the work of the BRACU Duburi team. They are **not**
in this repository and are not published by it. Ask before sharing any of it.

## Reaching it

```bash
python3 tools/bench/library_find.py                          # what each year holds
python3 tools/bench/library_find.py --prop flare             # sets where somebody drew a flare
python3 tools/bench/library_find.py --kind video --year 2025
python3 tools/bench/library_find.py --copy 2025/datasets/practice-may/gate_flare_labelled
```

The library's address is not in the repository. A tool reads `$ARATI_LIBRARY`, else the first line
of `~/.arati/library_root` (`tools/library_root.py`), and stops with instructions if it is not
there. `library('2025', 'raw_videos')` is a path inside it.

**An agent on the development box can read it the same way.** It is mounted, so `Read` and `ls` work
on any path the finder prints. It is a slow mount: copy a set with `--copy` before training on it.
**Treat it as read-only.** The storage machine keeps everything and other work runs there.

## Inside a year

| folder | what it holds |
|---|---|
| `raw_videos/` | films as the camera wrote them |
| `raw_images/` | frames pulled out of films, no labels |
| `datasets/` | labelled pictures |
| `models/` | trained detectors |
| `detector-runs/` | 2025 only: whole training runs, with settings and curves |

`INDEX.md` at the root lists every folder with the boxes drawn in it, and `index.jsonl` is the same
for a program. `where-it-came-from.tsv` has each file's first home.

## What is in it for SAUVC

| prop | labelled sets | caution |
|---|---|---|
| gate and flare together | `2025/datasets/practice-may/gate_flare_labelled` (509 gates, 425 flares), `gate_flare_old`, `gate_flare_first` | one pool, one week, and the three overlap |
| gate, clear water | 2023 and 2025 RoboSub sets | RoboSub's gate has a divider and pictures on it |
| gate, green water | `2024/datasets/june-practice/gate`, 20,134 frames | **no labels with them**, and the hardest water we have |
| drum | none | the closest is other teams' sets, in the data root under `datasets/universe` |

## What the films show

Every film that opens was looked at on 2026-12-24, as a sheet of frames spread over its length. The names below
are paths under the library. Nobody has watched them all through.

| you need | use | what you see |
|---|---|---|
| the floor from above, tiles | `2025/raw_videos/final_run/bin.mkv`, `final_run/octagon_Bottom.mkv` | RoboSub 2025, our own bottom camera, props on the floor |
| the floor from above, another pool | `2025/raw_videos/practice-others/2025-07-09_13.10.05.mp4`, and `bin/videos/bin_100-feet.mp4`, `bin_clip.mp4` beside it | indoor tiles, and a blue mosaic |
| the floor in hard sun | `2025/raw_videos/robosub/clips/octagon/octagon_1.mp4`, `octagon_2.mp4`, and `bin+oct_1.mkv` in the RoboSub day-1 folder | noon light moving over the floor, brighter than the floor's own marks |
| the floor in low sun | `2025/raw_videos/robosub/robosub_testing1_basestation_wins/`, the 12 August 17:26 film | long, slow bands of light |
| the floor from above, the latest season | `2026/raw_videos/robosub-bottom-camera/` | RoboSub 2026 |
| small things on a floor, with boxes | `2026/datasets/octagon-june-30`, `octagon-july-3`, `octagon-both-split` (990 different pictures: the last set is most of the first two again) | cards on white tiles from the bottom camera, the hull's frame in view. The nearest we have to a ball or a drum from above |
| a SAUVC-like gate and a yellow flare | `2025/raw_videos/practice-may/gate_flare*`, `navy-pool/navy_HQ.mp4`, `2026/datasets/practice/v1` (42 flares, 20 gates) | clear blue water; sun on the floor in the navy pool |
| thin upright poles | `2025/datasets/practice-slalom`, `TASK_2_SALOM/revs/salom` | red and white pipes, the shape of a flare |
| sun on walls and floor, with a gate | `2025/datasets/from-roboflow/prequalification-gate` | the hardest light in the library. Its pictures have been turned and recoloured: do not read sizes or colours off them |
| murky water | `2024/raw_videos/june-practice`, `2025/raw_videos/practice-february`, `2023/datasets/gate_nokib`, `2024/datasets/kib-pool` | the gate fades out within a few metres |

**Not in it:** an orange flare, bump flares, a cloth or sheet on the floor, a real drum, or any gyro log beside a
film. `2025/datasets/practice-may/gate_flare_labelled` has at least one gate box that covers half the picture and no
gate: look at a sample before trusting it.

**The same film sits under several names.** 18 of the films are byte for byte copies of another. The ones that
would fool a split: `final_run/bin` is also `raw_images/bin_practice/bin`, `final_run/gate_back` is `Salon_normal`,
`NHQ_gate_flare_v3` is `2025-05-07_13.58.40`, `torpedo_mirpur_v2` is the 25 June 09:27 film, and the Mirpur gate and
torpedo films are the 29 June Cockpit recordings. Compare checksums before calling two films two pools.

[measured-bars](../measured-bars.md) has what the bottom camera's reader makes of the downward ones.

**Key point: the green-water gate frames are the useful gap.** The open question in
[the model pipeline](model-pipeline.md) is whether a detector works in a pool it has never seen, and
these are 20,134 frames of water that no score in [measured-bars](../measured-bars.md) mentions, waiting
for labels.

## Before training on it

- **Split by pool and day, never by frame.** The same frame sits in several sets under several names.
- **Count boxes, not class names.** `2025/datasets/practice-others/bin/bin_mini` names ten classes and
  has no flare in it. The finder counts boxes for this reason.
- **`from-roboflow/` is not ours.** Read its own README and licence first.
- **Left out on purpose:** simulation, films with boxes already drawn on them (they were 60 % of one
  training set, and cost it), dry-land practice, and all but the best checkpoint of each old run.
