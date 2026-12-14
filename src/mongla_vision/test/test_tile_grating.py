"""The floor as an instrument -- and the negative controls that shaped it.

Read the negatives first. Three discriminants were tried against a smooth
illumination gradient, which is what an underwater scene with light falloff
actually looks like. Two of them ACCEPTED it:

    share of spectral energy   35 % for the ramp vs 5 % for a real grid
    angular prominence         377 for the ramp vs 194 for a rotated grid
    harmonic at 2f             2164 for the ramp vs 6 for a real grid

Every one of those numbers looks like a finding. The test that works is where
the peak sits in the RADIAL spectrum: a ramp and a vignette peak at radius 2,
the lowest bin, because they ARE the lowest frequency; a grid peaks at radius 8
with essentially nothing inside it; white noise is flat at ratio 1.02.

So these tests are not decoration. They are the reason the module has one gate
instead of three wrong ones.
"""
import math

import numpy as np
import pytest

from mongla_vision.flow.tile_grating import (
    Grating, detect, measure, shift_from_phase,
)

RNG = np.random.default_rng(0)


def grid(n=256, period=32.0, angle_deg=0.0, phase=0.0, noise=0.0, sine=False):
    """A square pool-tile floor, rotated and noised to order."""
    y, x = np.mgrid[0:n, 0:n].astype(np.float32)
    t = math.radians(angle_deg)
    u = x * math.cos(t) + y * math.sin(t)
    v = -x * math.sin(t) + y * math.cos(t)
    f = (lambda z: np.sin(z)) if sine else (lambda z: np.sign(np.sin(z)))
    im = 128 + 50 * (f(2 * np.pi * u / period + phase)
                     + f(2 * np.pi * v / period + phase))
    if noise:
        im = im + RNG.normal(0, noise, im.shape)
    return np.clip(im, 0, 255).astype(np.uint8)


# --------------------------------------------------------------------------- #
#  NEGATIVE CONTROLS -- each one refused a different wrong design
# --------------------------------------------------------------------------- #
def test_a_smooth_gradient_is_NOT_a_grating():
    """The control that killed two designs. An illumination ramp is a single
    half-cycle; it never repeats, so it is not periodic however much energy it
    concentrates."""
    assert detect(np.tile(np.linspace(0, 255, 256, dtype=np.uint8), (256, 1))) is None


def test_a_diagonal_gradient_is_NOT_a_grating():
    yy, xx = np.mgrid[0:256, 0:256]
    assert detect(((xx + yy) / 2).astype(np.uint8)) is None


def test_a_vignette_is_NOT_a_grating():
    """A dive light's falloff. Radially symmetric, peaks at DC."""
    yy, xx = np.mgrid[0:256, 0:256]
    vig = (200 * np.exp(-((yy - 128) ** 2 + (xx - 128) ** 2) / 2 / 80 ** 2))
    assert detect(vig.astype(np.uint8)) is None


def test_a_gradient_WITH_noise_is_still_refused():
    im = np.tile(np.linspace(0, 255, 256), (256, 1)) + RNG.normal(0, 15, (256, 256))
    assert detect(np.clip(im, 0, 255).astype(np.uint8)) is None


def test_white_noise_is_NOT_a_grating():
    assert detect(RNG.integers(0, 255, (256, 256)).astype(np.uint8)) is None


def test_a_flat_field_is_NOT_a_grating():
    assert detect(np.full((256, 256), 128, np.uint8)) is None


def test_too_small_an_image_is_refused():
    assert detect(np.zeros((16, 16), np.uint8)) is None


def test_a_nan_frame_is_refused_not_propagated():
    im = np.full((64, 64), np.nan, np.float32)
    assert detect(im) is None


# --------------------------------------------------------------------------- #
#  POSITIVE -- scored against KNOWN truth, never against another estimator
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize('period', [16.0, 21.0, 24.0, 32.0, 40.0, 48.0])
def test_the_period_is_recovered_within_one_percent(period):
    """Sub-bin interpolation earns its place here: without it a 48 px grid
    reads back as 51.2 px, a 6.67 % error that lands on every height and so on
    every velocity derived from one."""
    g = detect(grid(period=period))
    assert g is not None
    assert abs(g.period_px - period) / period < 0.01


@pytest.mark.parametrize('angle', [0.0, 7.0, 15.0, 30.0, 44.0, 60.0, 75.0])
def test_the_grid_angle_is_recovered_within_one_degree(angle):
    """The headline. This is an ABSOLUTE heading in the pool frame -- tiles
    are laid square to the walls -- obtained with no prop, no detection and no
    landmark in view."""
    g = detect(grid(period=32.0, angle_deg=angle))
    assert g is not None
    err = min(abs(g.angle_deg - angle % 90.0),
              90.0 - abs(g.angle_deg - angle % 90.0))
    assert err < 1.05, f'{angle} -> {g.angle_deg}'


def test_it_survives_heavy_blur_which_is_the_whole_point():
    """Turbid water is the case this exists for. Blur destroys the corners a
    feature tracker needs and leaves the carrier untouched -- a low-pass filter
    cannot move a spectral peak. Measured: 21 px of Gaussian blur changes the
    recovered period by nothing at all."""
    import cv2
    clean = detect(grid(period=32.0, angle_deg=20.0))
    for k in (5, 11, 21):
        blurred = detect(cv2.GaussianBlur(grid(period=32.0, angle_deg=20.0),
                                          (k, k), 0))
        assert blurred is not None, f'lost at {k} px blur'
        assert abs(blurred.period_px - clean.period_px) < 0.5
        assert abs(blurred.angle_deg - clean.angle_deg) < 0.5


def test_it_survives_a_dim_low_contrast_scene():
    """Depth and turbidity both cut contrast. The peak's POSITION is what
    carries the information, and scaling every pixel cannot move it."""
    dim = (grid(period=32.0) * 0.3 + 90).astype(np.uint8)
    g = detect(dim)
    assert g is not None and abs(g.period_px - 32.0) < 0.5


def test_a_sine_grid_works_as_well_as_a_square_one():
    g = detect(grid(period=32.0, sine=True))
    assert g is not None and abs(g.period_px - 32.0) < 0.5


def test_noise_degrades_it_gracefully_and_then_it_REFUSES():
    """It must not fail loudly-wrong. Past its SNR it returns None, which is
    where LK flow takes over -- the two methods are complementary, and the
    literature says so (ADOPT beats DIC above 10 dB, DIC wins below)."""
    assert detect(grid(noise=10)) is not None
    assert detect(grid(noise=30)) is not None
    assert detect(grid(noise=90)) is None


# --------------------------------------------------------------------------- #
#  what the grating is FOR
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize('h_true', [0.6, 1.0, 1.5, 2.0])
def test_height_comes_off_the_floors_own_tile_size(h_true):
    """`h = f * tile_m / pitch_px`. Height is the term that multiplies every
    optical-flow velocity, and today it comes from a bbox or a guess.

    On a 25 mm mosaic tile -- the common competition-pool surface -- the whole
    working depth range is inside the envelope.
    """
    f_px, tile_m = 1027.9, 0.025
    period = f_px * tile_m / h_true          # what that height would look like
    g = detect(grid(n=384, period=period))
    assert g is not None, f'refused at h={h_true} (period {period:.1f} px)'
    assert abs(g.height_m(f_px, tile_m) - h_true) < 0.05 * h_true


def test_the_operating_envelope_is_stated_not_assumed():
    """A big-tile pool at low altitude is outside this instrument. Five
    cycles must fit in frame, so the usable height depends on the venue's tile
    size -- which is a world constant that must be measured on deck, never
    inherited from the last pool."""
    from mongla_vision.flow.tile_grating import usable_height_m

    lo_big, _ = usable_height_m(1027.9, 0.15, 480)
    lo_mosaic, hi_mosaic = usable_height_m(1027.9, 0.025, 480)
    assert lo_big > 1.5, 'a 150 mm tile needs real altitude'
    assert lo_mosaic < 0.5 < hi_mosaic, 'a 25 mm tile covers the working range'


def test_the_envelope_refuses_nonsense_inputs():
    from mongla_vision.flow.tile_grating import usable_height_m

    lo, hi = usable_height_m(0.0, 0.15, 480)
    assert math.isnan(lo) and math.isnan(hi)


def test_height_is_NaN_rather_than_infinite_on_a_degenerate_period():
    g = Grating(period_px=0.0, angle_deg=0.0, phase=(0.0, 0.0), strength=1.0)
    assert math.isnan(g.height_m(1000.0, 0.15))


def test_the_heading_is_reported_modulo_ninety_and_says_so():
    """A square grid cannot tell one wall from another. The four-fold
    ambiguity is REAL and is returned rather than resolved by invention."""
    g = Grating(period_px=32.0, angle_deg=10.0, phase=(0.0, 0.0), strength=1.0)
    assert g.heading_deg() == pytest.approx(10.0)
    assert g.heading_deg(mount_yaw_deg=100.0) == pytest.approx(0.0)


def test_phase_shift_is_wrapped_to_half_a_period():
    a = detect(grid(period=32.0, phase=0.0))
    b = detect(grid(period=32.0, phase=0.5))
    assert a is not None and b is not None
    d = shift_from_phase(a, b)
    assert d is not None and abs(d) <= 32.0 / 2.0 + 1e-6


def test_a_changed_height_refuses_the_phase_comparison():
    """Different carrier, so the phase difference is meaningless."""
    a = detect(grid(period=32.0))
    b = detect(grid(period=16.0))
    assert shift_from_phase(a, b) is None


def test_shift_from_phase_handles_missing_inputs():
    assert shift_from_phase(None, None) is None


# --------------------------------------------------------------------------- #
#  measure(): decimation, which is what makes this affordable at all
# --------------------------------------------------------------------------- #
def test_decimation_preserves_the_measurement():
    """The cost argument. A full 640x480 pass is 28.90 ms -- an entire frame
    budget at 30 Hz. At /3 it is ~1.5 ms. Decimation is free here because the
    quantity read is a COARSE frequency and an area-average is a low-pass
    filter, which cannot move a peak far below its cutoff."""
    from mongla_vision.flow.tile_grating import measure

    im = grid(n=480, period=26.0, angle_deg=17.0)
    full = detect(im)
    dec = measure(im, decimate=3)
    assert full is not None and dec is not None
    assert abs(dec.period_px - full.period_px) / full.period_px < 0.02
    assert abs(dec.angle_deg - full.angle_deg) < 0.5


def test_the_period_is_returned_in_FULL_frame_pixels():
    """Getting this wrong divides every height by the decimation factor,
    silently. It is done once here rather than at each call site."""
    from mongla_vision.flow.tile_grating import measure

    im = grid(n=480, period=30.0)
    dec = measure(im, decimate=3)
    assert dec is not None
    assert abs(dec.period_px - 30.0) < 1.0


def test_measure_still_refuses_the_negative_controls():
    """Decimation must not turn a gradient into a grating."""
    from mongla_vision.flow.tile_grating import measure

    assert measure(np.tile(np.linspace(0, 255, 480, dtype=np.uint8), (480, 1))) is None
    assert measure(RNG.integers(0, 255, (480, 480)).astype(np.uint8)) is None


def test_measure_handles_no_frame():
    from mongla_vision.flow.tile_grating import measure

    assert measure(None) is None


# --------------------------------------------------------------------------- #
# A lane line in view (B-144, measured-bars section 101). One dark stripe
# carries more spectral energy than the whole tile grid; the grating read
# ~100 px whatever the truth, up to 146 % wrong, on a floor every pool has.

def tiled_floor_with_lane(period, angle_deg, lane_px, W=640, H=480, seed=0):
    rng = np.random.default_rng(seed)
    yy, xx = np.mgrid[0:H, 0:W].astype(float)
    t = math.radians(angle_deg)
    u = (xx - W / 2) * math.cos(t) + (yy - H / 2) * math.sin(t)
    v = -(xx - W / 2) * math.sin(t) + (yy - H / 2) * math.cos(t)
    gw = max(1.5, period * 0.06)
    grout = (np.mod(u, period) < gw) | (np.mod(v, period) < gw)
    g = np.where(grout, 120.0, 200.0)
    if lane_px > 0:
        g[np.abs(v - period * 0.5) < lane_px / 2] = 25.0
    g += rng.normal(0, 6, g.shape)
    return np.clip(g, 0, 255).astype(np.uint8)


LANE_CASES = [(p, a, w) for p in (42.0, 65.0, 88.0) for a in (3.0, 8.9, 31.0, 62.0)
              for w in (0.3, 0.5, 0.8)]


@pytest.mark.parametrize('period,angle,lane', LANE_CASES)
def test_a_lane_line_in_view_does_not_move_the_period(period, angle, lane):
    g = measure(tiled_floor_with_lane(period, angle, period * lane))
    # A refusal is allowed (it says "no instrument"); a wrong number is not.
    if g is not None:
        assert abs(g.period_px / period - 1.0) < 0.02, g


def test_a_lane_line_in_view_still_leaves_an_answer_most_of_the_time():
    answered = sum(measure(tiled_floor_with_lane(p, a, p * w)) is not None
                   for p, a, w in LANE_CASES)
    assert answered >= 0.85 * len(LANE_CASES), answered


def test_the_peak_is_located_to_a_fraction_of_a_percent():
    # The power centroid it now uses read a lane-free sweep at 0.02 % median,
    # 0.1 % worst; the three-point parabola before it, 0.34 % and 0.9 %.
    errs = []
    for p in np.linspace(40, 90, 11):
        for a in np.linspace(0, 85, 9):
            g = measure(tiled_floor_with_lane(p, a, 0.0))
            assert g is not None
            errs.append(abs(g.period_px / p - 1.0))
    assert max(errs) < 0.004, max(errs)


# A tilted camera (measured-bars section 123). It sees square tiles as oblong,
# and reading one grout direction put the height 9 % high at 20 degrees.

def seen_from(h, tilt, tilt_dir, yaw, tile=(0.05, 0.05), f=1028.0, W=640, H=480):
    """Tiles on a floor `h` metres below a camera tilted by `tilt` degrees."""
    ss = 2
    y, x = np.mgrid[0:H * ss, 0:W * ss].astype(np.float64)
    rays = np.stack([((x + .5) / ss - W / 2) / f, ((y + .5) / ss - H / 2) / f,
                     np.ones_like(x)], -1)
    a, k = math.radians(tilt), math.radians(tilt_dir)
    ax = (-math.sin(k), math.cos(k), 0.0)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    R = np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K
    p = rays @ R.T
    X, Y = h * p[..., 0] / p[..., 2], h * p[..., 1] / p[..., 2]
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    u, v = X * c + Y * s + .013, -X * s + Y * c + .021
    g = np.where((np.mod(u, tile[0]) < .06 * tile[0])
                 | (np.mod(v, tile[1]) < .06 * tile[1]), 120.0, 200.0)
    g = g.reshape(H, ss, W, ss).mean((1, 3))
    return (g + np.random.default_rng(0).normal(0, 5, g.shape)).clip(0, 255).astype(np.uint8)


TILTS = [(t, d, y) for t in (0, 10, 20) for d in (0, 35, 110) for y in (4, 40, 71)]


@pytest.mark.parametrize('tilt,tilt_dir,yaw', TILTS)
def test_a_tilted_camera_still_reads_the_true_height_and_heading(tilt, tilt_dir, yaw):
    g = measure(seen_from(0.8, tilt, tilt_dir, yaw))
    assert g is not None
    assert abs(g.height_m(1028.0, 0.05) / 0.8 - 1.0) < 0.01
    off = (g.heading_deg() - yaw + 45.0) % 90.0 - 45.0
    assert abs(off) < 0.3, g


@pytest.mark.parametrize('tile', [(0.05, 0.055), (0.05, 0.0665)])
def test_oblong_tiles_are_refused_not_read_along_either_side(tile):
    for yaw in (4, 40, 71):
        assert measure(seen_from(0.8, 0, 0, yaw, tile)) is None


def test_stripes_are_not_tiles():
    im = np.tile(np.where(np.arange(480) % 40 < 3, 120, 200), (480, 1)).astype(np.uint8)
    assert measure(im) is None
