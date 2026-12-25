# The model pipeline, from footage to the chip

How a detector is made, checked and put on the vehicle, step by step, with the tool for each
step and the gate it has to pass. The detectors in `models/` are development harnesses; the real
ones are trained close to the event and swapped on water days. So this pipeline is a workflow
we run under time pressure, and every step has to be a command that can fail.

The research behind the order (sources, rejected options, what would reverse it) is the report
*YOLO on Hailo 8 model pipeline*, kept in `arati_data/research/` beside the data. Its finding,
in one line: speed is settled, and the open question is whether a model trained in other pools
works in a pool it has never seen. Every step below is ordered by that question.

## What is settled, and what is not

| | state | evidence |
|---|---|---|
| yolov8n runs in one context, 319 FPS on the chip; yolo11n needs three, 98 FPS | RUNS TODAY | [measured-bars](../measured-bars.md) §98, [hailo-vision](hailo-vision.md) §3 |
| A random-split mAP50 of 0.98 to 0.995 says the model transfers to a new pool | **not shown** | a random split puts near-copies of training frames in the test set |
| INT8 costs 0.04 to 0.06 mAP50 on the chip against the `.pt` | RUNS TODAY | measured-bars §1 |
| The confidence bar belongs to the weights, in the sidecar | RUNS TODAY | measured-bars §59, `detection/hailo.py` |

## The steps

Everything that makes a detector is in [`training/`](https://github.com/Compasless/arati_ws/tree/main/training), one file a step, each with a `--self-test`;
its README is the guide, the day's own pool first. This table says what each step must not let through.

| # | step | tool | gate |
|---|---|---|---|
| 1 | Record each pool, with an empty-water segment | `tools/pool/pool_record.sh` | every run has frames with no prop |
| 2 | Label the film: two models, a track, then a person | `training/label.py`, `training/review.py` | a prop is labelled only when followed through the film; the doubtful are answered once a prop |
| 3 | Say what each set's words mean, by looking | `training/mix.yaml` | seven pictures of every class seen by a person before it is mapped |
| 4 | Pack | `training/pack.py` | no near-copies; nothing like an exam picture, whichever team's set it came in |
| 5 | Find what a set never marked | `training/fill.py` | two of three models agree, or the picture is left out |
| 6 | Train | `training/train.py`, `training/monitor.py` | one recipe, one question |
| 7 | Judge | `training/judge.py` | pools no model saw, against the best published model; **the curve of the run is not evidence** |
| 8 | The colour reader | `training/hue.py` | its own unseen pool |
| 9 | Quantise and judge again in the chip's 8 bits | `tools/bench/hailo_compile.sh --calib-pictures PACK`, `training/chip.py` | what the chip costs in AP and in false boxes, on the same exam |
| 10 | Score on the chip itself | `tools/bench/hef_map.py`, `tools/bench/hailo_int8_shift.py` | the emulated answer holds |
| 11 | Set the sidecar bar | `tools/studies/conf_bar.py` | `recommended_conf` measured on held-out frames, written in the ledger |
| 12 | Deploy the weights, reader and sidecar together; keep the previous set | `kutum/deploy.sh` | the previous set is on the vehicle and the rollback was rehearsed |

**Key point: the fallback is a step, not a hope.** If a new compile is not finished by the time
set beforehand, the previous HEF and sidecar fly, unchanged.

## Shape and colour are two questions

Teams agree on what a flare or a drum looks like and seldom on its colour: two sets in five name none. So the
detector finds `gate`, `flare`, `flare_orange`, `drum` and `ball`, learnt from every set, and a reader of 370 kB
(`detection/named.py`, taught by `training/hue.py`) names the colour from the box and the water beside it. It
keeps the mean of a prop's last ten looks, so one bad picture does not rename it, and says plain `flare` while no
colour is likely enough. Missions, courses and trackers see one detector with the stack's own names. The orange
flare is a class of its own because its cloth is red in many pools: its shape tells it, not its colour.

## Our own data

Every pool since 2023, by year, with its labels and the detectors trained on it, is in
[the data library](data-library.md). Look there before recording or labelling anything again.

## Data from other teams

Other teams publish labelled sets of the same props from their own pools. They are the cheapest
held-out data there is, with two rules:

- **Keep each team's published split.** Their train, valid and test sets are used as they were
  published: never re-split, capped or shuffled. The held-out source contributes only its own
  test split; its train and valid are left out.
- **Drop copies.** Teams fork each other's datasets, so one frame can sit in two sets under two
  names. `pool_holdout.py` drops any training frame within 4 bits of a held-out frame's 64-bit
  difference hash. On the first real build it dropped 327 copies of 237 held-out test frames,
  308 of them in one other team's set; without it the held-out score would have read high.

Every team names the props its own way (`Red pail`, `red_tub`, `Blue Bucket`, `ember-biru` are one drum), and
some words mean another thing in another set: `flare` is the orange flare in most, all flares in some, and the
glare of a car's lamps in one. No keyword rule survives that, so `training/mix.yaml` holds one line a set,
written after looking at it.

The datasets live in `arati_data/datasets/`, outside git, each with a `SOURCE.md` naming its
author and licence.

## Levers, in the order to try them

Each lever is a bead under epic `5ew` with its bar written in. They are tried only after step 4
gives a held-out number, because without it no lever can be ranked.

| lever | bead | when |
|---|---|---|
| held-out split and empty-water false positives | 5ew.2 | first; it tests the premise |
| hard negatives from each pool | 5ew.3 | if false positives appear on empty water |
| fine-tune from the last `best.pt`, early layers frozen | 5ew.4 | every retrain on a new pool |
| calibration set: 256 / 512 / 1024 frames from the new pool | 5ew.5 | every compile |
| read what the compiler applied (`.auto.alls`) | 5ew.6 | once per Dataflow Compiler version |
| noise and blur augmentation | 5ew.7 | if the held-out gap is large |
| distillation from a larger teacher | 5ew.8 | overnight, after the above |
| host NMS cost at the 0.05 floor | 5ew.9 | before any on-chip NMS switch |

**Rejected:** optimisation level 3 (exhausts 32 GB of RAM in reported cases), PyTorch QAT (the
compiler quantises again), unstructured sparsity (no evidence the compiler uses zeros), image
enhancement before detection (measured in 17 configurations, never positive).

## Results

**Everything measured before 2026-12-25 on the `sauvc-finals` split is void** (0.764, 0.882, 0.872, 0.879 and
the family comparison on it): a label drawn as an outline was read as a box somewhere else, in 5 862 of its
pictures ([BUGS](../BUGS.md) B-211). What stands of that work is its lesson: audit the labels before believing a
held-out number, on a random sample big enough to count (48, not 16), against the team's original class names.

The exam since then, its bar and every score are in [measured-bars](../measured-bars.md) §166.
