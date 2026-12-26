"""The pool map (instruments `poolMap`) draws what the course file claims, and no more.

Run in node against the served panel, with a DOM that records what is drawn:
- a prop the file calls a nominal is drawn dashed amber and named "(nominal)";
- Arati is always on the map once there is a pose: solid red when the
  filter is anchored in the pool, hollow amber and labelled "by its start"
  when it is only placed by where it started, so an assumption never looks
  like a measurement;
- placing by the start turns odometry into the pool frame correctly;
- a go_to target is circled at its own tolerance.
"""
import json
import pathlib
import shutil
import subprocess

import pytest

pytestmark = pytest.mark.skipif(not shutil.which('node'), reason='node not installed (the Pi, CI)')

PANELS = pathlib.Path(__file__).resolve().parents[1] / 'panels'

HARNESS = r"""
const drawn = [];
function node(tag) { const n = { tag, attrs: {}, kids: [], setAttribute(k, v) { this.attrs[k] = String(v); },
  append(...k) { this.kids.push(...k); }, addEventListener() {} }; drawn.push(n); return n; }
global.document = { createElementNS: (_, t) => node(t), createElement: (t) => node(t), querySelector: () => null,
  head: { append() {} } };
const module = { exports: {} };
const CAMERAS = ["forward", "downward"], VERBS = {}, TUNABLE = {}, THEME_CSS = "";
%(src)s
const [course, pose, target, px] = JSON.parse(process.argv[process.argv.length - 1]);
module.exports.poolMap(course, pose, [], [], target, px ? { px } : undefined);
process.stdout.write(JSON.stringify(drawn.map((n) => ({ tag: n.tag, attrs: n.attrs,
  text: n.kids.filter((k) => typeof k === "string").join("") }))));
"""

COURSE = {'course': 't', 'pool': {'outline': [[0, -5], [0, 5], [20, 5], [20, -5]], 'floor': []},
          'props': [{'name': 'gate', 'x_m': 10, 'y_m': 0, 'bearing_deg': 0, 'width_m': 1.5,
                     'measured': True},
                    {'name': 'flare', 'x_m': 6, 'y_m': 2, 'bearing_deg': None, 'width_m': None,
                     'measured': False}],
          'unplaced': [{'name': 'drum'}]}


def _draw(pose, target=None, px=None, course=None):
    src = (PANELS / 'common.js').read_text() + (PANELS / 'instruments' / 'extension.js').read_text()
    # The script on stdin: as one `-e` argument the panels passed the 128 KiB
    # a single argument may hold.
    out = subprocess.run(['node', '-', json.dumps([course or COURSE, pose, target, px])],
                         input=HARNESS % {'src': src}, capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout)


def _hulls(drawn):
    # The hull is the one polygon in Arati's inks; the pool outline is sea-blue.
    return [n for n in drawn if n['tag'] == 'polygon'
            and n['attrs'].get('stroke') != 'var(--mb-sea)']


def test_a_nominal_prop_says_so_and_a_measured_one_is_solid():
    d = _draw(None)
    texts = {n['text'] for n in d if n['tag'] == 'text'}
    assert 'flare (nominal)' in texts and 'gate' in texts
    assert not any('drum' in t for t in texts), 'an unplaced prop was drawn'
    flare = [n for n in d if n['tag'] == 'circle' and n['attrs'].get('stroke') == 'var(--mb-amber)']
    assert flare and all(n['attrs'].get('stroke-dasharray') for n in flare)


def test_arati_is_drawn_as_what_its_position_is():
    assert _hulls(_draw(None)) == []
    pose = {'x': 3.0, 'y': 1.0, 'yaw': 0.0, 'sigma': 0.3}
    (solid,) = _hulls(_draw({**pose, 'placed': False}))
    assert solid['attrs']['fill'] == 'var(--mb-red)'
    d = _draw({**pose, 'placed': True})
    (hollow,) = _hulls(d)
    assert hollow['attrs']['fill'] == 'none' and hollow['attrs']['stroke'] == 'var(--mb-amber)'
    assert 'by its start' in {n['text'] for n in d if n['tag'] == 'text'}


def test_placing_by_the_start_turns_odometry_into_the_pool():
    """Started at odom (1, 2) heading east: a metre further east is a metre
    toward the gate (+x), and its heading there is bearing 0."""
    out = subprocess.run(['node', '-'], input=HARNESS.split('const [course')[0] % {
        'src': (PANELS / 'common.js').read_text() + (PANELS / 'instruments' / 'extension.js').read_text()}
        + 'process.stdout.write(JSON.stringify(module.exports.placeByStart('
          '{x: 1, y: 3, yaw: Math.PI / 2}, {x: 1, y: 2, yaw: Math.PI / 2})));',
        capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
    p = json.loads(out.stdout)
    assert abs(p['x'] - 1.0) < 1e-9 and abs(p['y']) < 1e-9 and abs(p['yaw']) < 1e-9, p


def test_a_go_to_is_circled_at_its_tolerance():
    d = _draw(None, {'x': 12.0, 'y': -2.0, 'tol': 0.5})
    rings = [n for n in d if n['tag'] == 'circle' and n['attrs'].get('stroke') == 'var(--mb-red)'
             and n['attrs'].get('cx') == '-2' and n['attrs'].get('cy') == '-12']
    assert rings and rings[0]['attrs']['r'] == '0.5'


ROWS = r"""
function node(tag) { return { tag, attrs: {}, kids: [], setAttribute(k, v) { this.attrs[k] = String(v); },
  append(...k) { this.kids.push(...k); }, addEventListener() {} }; }
global.document = { createElementNS: (_, t) => node(t), createElement: (t) => node(t), querySelector: () => null,
  head: { append() {} } };
const module = { exports: {} };
const CAMERAS = ["forward", "downward"], VERBS = {}, TUNABLE = {}, THEME_CSS = "";
%(src)s
const course = JSON.parse(process.argv[process.argv.length - 1]);
const text = (n) => typeof n === "string" ? n : (n.kids || []).map(text).join(" ");
process.stdout.write(module.exports.drawMap({ course }, false).map(text).join("\n"));
"""


def _rows(course):
    src = (PANELS / 'common.js').read_text() + (PANELS / 'instruments' / 'extension.js').read_text()
    out = subprocess.run(['node', '-', json.dumps(course)], input=ROWS % {'src': src},
                         capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
    return out.stdout


def test_a_blank_venue_says_how_to_fill_it_and_a_filled_one_does_not():
    """Kutum on the real board, 2026-11-22: the deck's pool was the blank
    venue and the Map showed only dashes, while flow refused every interval."""
    blank = {'course': 'pool', 'pool': {'depth_m': None, 'floor': []}, 'props': []}
    assert 'blank venue no floor, so flow refuses every interval' in _rows(blank)
    filled = {'course': 'pool', 'pool': {'depth_m': 2.0, 'floor': []}, 'props': []}
    assert 'blank venue' not in _rows(filled)


def _label_px(drawn, words):
    """A label's size on screen: its font size over the metres one pixel spans."""
    svg = next(n for n in drawn if n['tag'] == 'svg')
    _, _, w_m, h_m = (float(v) for v in svg['attrs']['viewBox'].split())
    lab = next(n for n in drawn if n['tag'] == 'text' and words in n['text'])
    return float(lab['attrs']['font-size']), w_m, h_m


@pytest.mark.parametrize('w,h', [(300, 260), (760, 265), (900, 520)])
def test_labels_keep_their_size_and_the_drawing_takes_the_panels_shape(w, h):
    """Seen on Kutum 2026-11-23: the Localization map at half height drew the
    pool as a square in the middle of a wide panel, its names at about 7 px.
    Given the drawing's size, the map spans the panel's shape and every name
    stays 12 px on screen, whatever the panel's size."""
    drawn = _draw(None, px={'w': w, 'h': h})
    font_m, w_m, h_m = _label_px(drawn, 'flare (nominal)')
    assert abs(w_m / h_m - w / h) < 1e-6, (w_m, h_m)
    assert abs(font_m / (w_m / w) - 12) < 1e-6, font_m / (w_m / w)


def test_the_grid_step_follows_the_pool_not_the_panel():
    """A 20 x 10 m pool in a wide panel kept 5 m squares only because the
    panel was wide; the step comes from what is drawn, so the same pool has
    the same grid at any panel shape."""
    def step(px):
        drawn = _draw(None, px=px)
        scale = next(n for n in drawn if n['tag'] == 'text' and n['text'].endswith(' m')
                     and n['attrs'].get('text-anchor') == 'end'
                     and n['attrs'].get('fill') == 'var(--mb-ink-2)')
        return scale['text']
    assert step({'w': 300, 'h': 300}) == step({'w': 1500, 'h': 300}) == '2 m'


def test_a_rulebook_zone_is_drawn_dashed_and_says_where_it_came_from():
    """The olympic course ships zones and no positions: the map shows where
    the rulebook says a prop may be, as a dashed amber box or line, and
    "(figure)" where only the not-to-scale figure places it."""
    course = {'course': 'o', 'pool': {'outline': [], 'floor': []}, 'props': [], 'unplaced': [],
              'zones': [{'name': 'gate_line', 'kind': 'line', 'points': [[10.8, -17], [10.8, 18]],
                         'source': 'rulebook', 'note': ''},
                        {'name': 'target_mat', 'kind': 'area', 'points': [[20, -9], [22, -1]],
                         'source': 'figure', 'note': ''}]}
    d = _draw(None, course=course, px={'w': 2000, 'h': 2000})
    texts = {n['text'] for n in d if n['tag'] == 'text'}
    assert {'gate line', 'target mat (figure)'} <= texts
    line = [n for n in d if n['tag'] == 'line' and n['attrs'].get('stroke') == 'var(--mb-amber)']
    box = [n for n in d if n['tag'] == 'rect' and n['attrs'].get('stroke') == 'var(--mb-amber)']
    assert line and box and all(n['attrs'].get('stroke-dasharray') for n in line + box)
    # The mat: 8 m east-west and 2 m north-south, north up.
    assert (float(box[0]['attrs']['width']), float(box[0]['attrs']['height'])) == (8, 2)


def test_a_zone_too_small_on_screen_for_its_name_is_drawn_unnamed():
    """Eight names centred on a 50 m pool piled into one blur: a box keeps
    its name only where the name fits inside it."""
    zone = lambda n, pts: {'name': n, 'kind': 'area', 'points': pts, 'source': 'rulebook', 'note': ''}  # noqa: E731
    course = {'course': 'o', 'pool': {'outline': [], 'floor': []}, 'props': [], 'unplaced': [],
              'zones': [zone('pool_walls', [[0, -30], [25, 20]]), zone('starting_zone', [[-0.7, -0.7], [0.7, 0.7]])]}
    d = _draw(None, course=course, px={'w': 300, 'h': 300})
    texts = {n['text'] for n in d if n['tag'] == 'text'}
    boxes = [n for n in d if n['tag'] == 'rect' and n['attrs'].get('stroke') == 'var(--mb-amber)']
    assert 'pool walls' in texts and 'starting zone' not in texts and len(boxes) == 2


def test_a_wide_pool_fills_a_wide_panel():
    """50 m east-west by 25 m north-south in a 600 x 300 panel: the width
    sets the scale, so the pool spans most of the panel, not a third."""
    course = {'course': 'o', 'pool': {'outline': [[0, -25], [0, 25], [25, 25], [25, -25]], 'floor': []},
              'props': [], 'unplaced': []}
    d = _draw(None, course=course, px={'w': 600, 'h': 300})
    (svg,) = [n for n in d if n['tag'] == 'svg' and 'viewBox' in n['attrs']]
    _, _, w, _ = (float(v) for v in svg['attrs']['viewBox'].split())
    assert 50 / w > 0.7, w            # 0.46 with the longer side for both


def _js(expression):
    src = (PANELS / 'common.js').read_text() + (PANELS / 'instruments' / 'extension.js').read_text()
    end = HARNESS.index('const [course')
    out = subprocess.run(['node', '-'], input=HARNESS[:end] % {'src': src} + f'process.stdout.write(JSON.stringify({expression}));',
                         capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout)


def test_a_fingers_line_becomes_the_few_points_that_say_the_same():
    wavy = [[n / 10, 0.05 * (-1) ** n] for n in range(101)] + [[10, e / 10] for e in range(1, 51)]
    few = _js(f'module.exports.fewPoints({json.dumps(wavy)}, 0.3)')
    assert len(few) == 3 and few[0] == wavy[0] and few[-1] == [10, 5] and abs(few[1][0] - 10) < 0.2


def test_the_way_is_drawn_as_the_curve_the_board_swims():
    """The same curve in the browser and in Arati (`line.py`), which has it from the firmware."""
    from arati_control import line
    way = [[0, 0], [3, 0], [5, 2], [5, 5]]
    here = _js(f'module.exports.swumCurve({json.dumps(way)})')
    there = line.curve([line.Point(*p) for p in way[1:]])
    assert len(here) == len(there) and all(abs(a - b) < 1e-6 for p, q in zip(here, there) for a, b in zip(p, q))


def test_a_finger_takes_the_nearest_prop_and_nothing_far_off():
    course = json.dumps({'props': [{'name': 'gate', 'x_m': 10, 'y_m': 0}, {'name': 'flare', 'x_m': 11, 'y_m': 0}]})
    assert _js(f'module.exports.propAt({course}, [10.6, 0], 1)') == 'flare'
    assert _js(f'module.exports.propAt({course}, [14, 0], 1)') is None


def test_the_drawn_way_is_on_the_map():
    d = _draw(None, course={**COURSE, 'path': [[0, 0], [10, 0], [10, 4]]})
    (way,) = [n for n in d if n['tag'] == 'polyline']
    drawn = [tuple(map(float, q.split(','))) for q in way['attrs']['points'].split()]
    for x, y in ((0, 0), (0, -10), (4, -10)):           # the curve the board swims goes through every point
        assert min(abs(a - x) + abs(b - y) for a, b in drawn) < 1e-6


def test_a_kept_way_is_drawn_with_its_name():
    d = _draw(None, course={**COURSE, 'path': [[0, 0], [10, 0]], 'ways': {'warmup': [[0, 0], [5, 0], [5, 5]]}})
    assert len([n for n in d if n['tag'] == 'polyline']) == 2 and any('warmup' in str(n) for n in d)


def test_the_run_is_laid_into_the_pool_as_the_vehicle_says_it_lies():
    # The pool's bearing 0 is east on the board's compass, and the start zone's middle 1 m north of where the path began.
    a = json.dumps({'pool': [90, 1, 0], 'here': [1, 5, 120], 'track': [[1, 0], [1, 5]],
                    'things': [{'name': 'flare_red', 'x_m': -1, 'y_m': 8, 'sd_m': 0.2, 'sure': True, 'hits': 9, 'mark': ''},
                               {'name': 'flare_red', 'x_m': 9, 'y_m': 9, 'sd_m': 2, 'sure': False, 'hits': 1, 'mark': ''}]})
    got = _js(f'module.exports.runInPool({a})')
    assert [round(got['here'][k], 6) for k in 'xy'] == [5, 0] and round(got['here']['yaw'], 4) == 0.5236
    assert [(round(t['x'], 6), round(t['y'], 6) + 0.0) for t in got['track']] == [(0, 0), (5, 0)]
    (red,) = got['seen']
    assert (round(red['x'], 6), round(red['y'], 6)) == (8, 2)
    assert _js('module.exports.runInPool({"things": []})') is None      # an older manager does not say how the pool lies
