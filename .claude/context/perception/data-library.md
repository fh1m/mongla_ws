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
