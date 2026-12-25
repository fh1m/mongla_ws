# Training: from a film of the pool to a detector on the chip

Everything that makes a detector is in this folder. Each step is one file, runs by itself, and has a
`--self-test`. The data never goes into git: it is under `$ARATI_DATA` (default `~/arati_data`).

```
 films, public sets ──► label.py ──► review.py ──► pack.py ──► fill.py ──► train.py ──► judge.py ──► chip.py ──► vehicle
                        boxes from    a person      one small   props a      one recipe   pools no     the same    hailo_compile.sh
                        two models    answers the   set, no     set forgot   after        model has    pools in
                        and a track   doubtful      copies      to mark      another      seen         8 bits
                                                                              └── monitor.py: watch it in a browser
```

## The day's own pool, the same day

The footage of this morning is worth more than any public set. From the film to a model:

```bash
training/from_run.py RUN_FOLDER --out ~/arati_data/datasets/runs/today          # a recorded run as pictures with everything known at each
training/label.py film.mkv --out ~/arati_data/datasets/labelled/today --model BEST.pt      # boxes and tracks
training/review.py ~/arati_data/datasets/labelled/today                                    # localhost:8790, one key a prop
training/pack.py --out ~/arati_data/training/packs/today --day ~/arati_data/datasets/labelled/today
training/train.py day --pack ~/arati_data/training/packs/today --set weights=BEST.pt       # on top of our best model
training/judge.py ~/arati_data/training/runs/day_today/weights/best.pt                     # no worse in the other pools
```

`label.py` keeps a prop only when it is followed through the film, so one bad frame makes no label. What it
cannot decide goes to `review.py`, where a person judges each prop once, not once a picture.

## The files

| file | what it does |
|---|---|
| `fetch.py`, `open_sets.txt` | the public sets, by name. Needs a Roboflow key; a signed-in browser does as well |
| `mix.yaml` | every source, and what its own class names mean here. Decided by looking: "flare" is the orange flare in most sets, and the glare of a car lamp in one |
| `pack.py` | one training set out of all of them, 640 px, no near-copies, nothing that looks like an exam picture |
| `fill.py` | a set that marks only the blue drum teaches that the red one is water: finds what was not marked, or takes the picture out |
| `recipes.yaml`, `train.py` | the settings, each recipe asking one question; one training after another |
| `water.py` | the same picture in another pool's water, for a recipe that asks for it |
| `sets.yaml`, `judge.py` | the exam: real pools no model saw. AP, props found, false boxes a picture, the orange flare told from the others |
| `chip.py` | the exam in the Hailo-8's 8 bits, on this machine, with no chip |
| `hue.py` | which colour a flare or a drum is. The detector only finds it |
| `from_run.py` | a recorded run (Recording tab: `training`) as pictures, each with depth, lean, turn rates, motors, speeds, boxes, the map and the mission's line at that instant |
| `label.py`, `review.py` | boxes for a new film, and a page to put them right |
| `monitor.py` | every run and every score at `localhost:8791`; `--also host:folder` for a second machine |

## What to believe

The curve of a run is measured on pictures like the ones it learnt from, and flatters it. Only `judge.py`
compares models. An exam set is never trained on, not even a copy of one of its pictures from another
team's set; the packer checks. When a model is chosen, a last run may take the exam sets in as well: it
cannot be judged any more, and should be the better for them.

Two habits that cost a day each: check what a class **shows** before mapping its name, and check that a
label file holds boxes: teams mix boxes and outlines, and an outline read as a box is a wrong box.
