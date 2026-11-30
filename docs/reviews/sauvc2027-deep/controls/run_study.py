#!/usr/bin/env python3
"""Reproduce actual-source allocation comparisons and declared offline probes."""
from __future__ import annotations

import argparse
import csv
import hashlib
import importlib.metadata
import importlib.util
import inspect
import itertools
import json
from pathlib import Path
import sys

import numpy as np
from scipy.signal import lfilter

from allocation_candidates import (
    ROW_SCALE, bounded_ls, command_bounds, geometry, max_direction_scale,
    rank_projection, uniform_scaled,
)
from probe_board import PR39, PR84, run_board


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def serializable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(type(value).__name__)


def host_probe(repo, document):
    path = repo / "src/mongla_control/mongla_control/geometric_allocation.py"
    module = load("audited_host_allocator", path)
    thrusters = tuple((t["motor_instance"], tuple(t["lever_arm_from_datum_m"]),
                       tuple(t["unit_direction_cad"])) for t in document["thrusters"])
    records = []
    for name, fixture in (("main_five_control", module.THRUSTERS),
                          ("final_seven_raw_CAD", thrusters)):
        allocator = module.GeometricAllocator(thrusters=fixture)
        # In this API `sway` selects row zero. No real-body sign is implied.
        result = allocator.allocate(sway=.1)
        records.append({"case": name, "rank": int(np.linalg.matrix_rank(allocator.b)),
                        "thrusts": result.thrusts, "achieved": result.achieved,
                        "refused": result.refused})
    assert "degenerate" not in records[0]["refused"]
    assert records[1]["refused"] == ("degenerate",)
    return {"source_sha256": hashlib.sha256(path.read_bytes()).hexdigest(), "cases": records}


def indi_units(repo, name):
    path = repo / "tools/bench/control_bench/indi.py"
    module = load(name, path)
    normalized_api = "torque_per_unit_nm" in inspect.signature(module.IndiRate).parameters
    rows = []
    for scale in (5., 20., 50.):
        args = {"inertia": .2, "k_rate": 2., "cutoff_hz": 30., "tau_limit": 1.}
        if normalized_api:
            args["torque_per_unit_nm"] = scale
        controller = module.IndiRate(**args)
        demand = controller.update(omega=0., omega_des=.01, tau_applied=0., dt=.002)
        required_nm = .2 * 2. * .01
        ratio = demand * scale / required_nm
        np.testing.assert_allclose(ratio, 1. if normalized_api else scale, atol=1e-12)
        rows.append({"declared_torque_per_unit_nm": scale, "required_increment_nm": required_nm,
                     "returned_demand": demand, "represented_increment_nm": demand * scale,
                     "amplification": ratio})
    return {"source_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            "synthetic_dimensional_fixture": True, "cases": rows}


def timing_identity():
    dt, hz, cutoff, delay_steps = .001, 3., 4., 20
    t = np.arange(0., 4., dt)
    alpha = dt / (dt + 1. / (2. * np.pi * cutoff))
    acceleration = np.sin(2. * np.pi * hz * t)
    delayed_actuation = np.sin(2. * np.pi * hz * (t - delay_steps * dt))
    a_f = lfilter([alpha], [1., -(1. - alpha)], acceleration)
    f_f = lfilter([alpha], [1., -(1. - alpha)], delayed_actuation)
    rms = float(np.sqrt(np.mean((a_f[2000:] - f_f[2000:]) ** 2)))
    digital_gain = alpha / abs(1. - (1. - alpha) * np.exp(-2j * np.pi * hz * dt))
    expected = np.sqrt(2.) * digital_gain * abs(np.sin(np.pi * hz * dt * delay_steps))
    np.testing.assert_allclose(rms, expected, atol=1e-9)
    aligned = lfilter([alpha], [1., -(1. - alpha)], delayed_actuation)
    assert np.max(np.abs(aligned - f_f)) == 0.
    return {"scope": "synthetic signal identity, not a vehicle stability simulation",
            "sample_dt_s": dt, "signal_hz": hz, "filter_cutoff_hz": cutoff,
            "extra_delay_s": dt * delay_steps, "same_filter_mismatched_age_rms": rms,
            "analytic_expected_rms": float(expected), "matched_age_rms": 0.}


def run(args):
    document, b = geometry()
    args.out.mkdir(parents=True, exist_ok=True)
    summary = {"scope": "offline algebra, actual-source probes and synthetic units/timing only",
               "input_step_sha256": document["input_sha256"],
               "datum": document["datum_definition"],
               "row_scale": ROW_SCALE, "normalized_bounds": [-1., 1.],
               "environment": {"python": sys.version, "numpy": importlib.metadata.version("numpy"),
                               "scipy": importlib.metadata.version("scipy")},
               "host_current": host_probe(args.host, document),
               "indi_current": indi_units(args.host, "indi_current_probe"),
               "indi_recovered": indi_units(args.recovered_host, "indi_recovered_probe"),
               "timing_identity": timing_identity()}
    availability = []
    for mask in range(128):
        live = [j for j in range(7) if not mask & (1 << j)]
        result = rank_projection(b[:, live], np.array([.25, -.1, .3, .07, -.05, .08]))
        qr = rank_projection(b[:, live], np.array([.25, -.1, .3, .07, -.05, .08]), driver="gelsy")
        np.testing.assert_allclose(result["achieved"], qr["achieved"], atol=1e-10)
        availability.append({"disabled_mask": mask, "live_count": len(live),
                             "rank": result["rank"],
                             "zero_row_mask": sum(1 << k for k in range(6)
                                                  if np.max(np.abs(b[k, live]), initial=0.) <= 1e-6),
                             "scaled_residual_norm": float(np.linalg.norm(ROW_SCALE * result["residual"]))})
    with (args.out / "availability.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=availability[0].keys())
        writer.writeheader(); writer.writerows(availability)
    summary["single_failure_ranks"] = [availability[1 << j]["rank"] for j in range(7)]
    corners = []
    for original in itertools.product((-1., 1.), repeat=7):
        want = b @ original
        unconstrained = rank_projection(b, want)
        uniform = uniform_scaled(b, want)
        bounded = bounded_ls(b, want, -np.ones(7), np.ones(7))
        assert bounded["scaled_error"] < 1e-8
        corners.append({"u_known_feasible": original, "want": want,
                        "minimum_norm_u": unconstrained["u"],
                        "minimum_norm_peak": float(np.max(np.abs(unconstrained["u"]))),
                        "uniform_scale": uniform["scale"],
                        "bounded_u": bounded["u"], "bounded_error": bounded["scaled_error"],
                        "bounded_kkt": bounded["kkt_violation"]})
    summary["corners"] = {"count": len(corners),
                          "uniform_unnecessarily_scaled": sum(x["uniform_scale"] < 1. - 1e-9 for x in corners),
                          "worst": min(corners, key=lambda x: x["uniform_scale"]),
                          "worst_bounded_error": max(x["bounded_error"] for x in corners)}
    # Actual board behavior uses normalized per-axis demands. Compare its own
    # scaled target against the same uniform-direction objective, not against
    # raw bounds from an unrelated convention.
    demands = [np.asarray(d) for d in itertools.product((-1., 0., 1.), repeat=6)]
    requests = [(0, 0, d) for d in demands]
    requests += [(1 << j, 0, [.1] * 6) for j in range(7)]
    board_rows, board_summary = [], {}
    for label, ref in (("pr39", PR39), ("pr84", PR84)):
        provenance, result = run_board(args.board, ref, document, requests)
        records = []
        for demand, native in zip(demands, result[:len(demands)]):
            assert native["ready"]
            want = np.asarray(native["authority"]) * demand
            optimum = max_direction_scale(b, want)
            residual = np.linalg.norm(ROW_SCALE * (b @ native["u"] - native["scale_translation"] * want))
            assert np.max(np.abs(native["u"])) <= 1. + 1e-7
            assert residual < 3e-6
            records.append({"demand": demand, "want": want, "native": native,
                            "oracle_scale": optimum["scale"], "oracle_u": optimum["u"],
                            "scale_gap": optimum["scale"] - native["scale_translation"],
                            "scaled_wrench_residual": residual})
            board_rows.append({"proposal": label, "demand": " ".join(map(str, demand)),
                               "native_scale": native["scale_translation"],
                               "lp_scale": optimum["scale"], "scale_gap": records[-1]["scale_gap"],
                               "scaled_wrench_residual": residual})
        worst = max(records, key=lambda x: x["scale_gap"])
        if label == "pr84":
            assert worst["scale_gap"] < 2e-6
        board_summary[label] = {"provenance": provenance, "uniform_cases": len(demands),
                                "largest_scale_gap": worst,
                                "single_loss_native": result[len(demands):]}
    with (args.out / "board_uniform_comparison.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=board_rows[0].keys())
        writer.writeheader(); writer.writerows(board_rows)
    summary["board_proposals"] = board_summary
    # Declared asymmetric and slew-limited scenario: normalized command fractions,
    # not a thrust calibration or suggested hardware settings.
    previous = np.linspace(-.3, .3, 7)
    lo, hi = command_bounds(np.full(7, -.45), np.full(7, .70), previous,
                            np.ones(7), np.full(7, 2.), .02, failed=(3,))
    want = np.array([2., 3., -2., .7, -.5, .4])
    result = bounded_ls(b, want, lo, hi)
    summary["bounded_increment_scenario"] = {"previous": previous, "lower": lo, "upper": hi,
                                             "want": want, **result}
    # Near-dependent stress fixture with a known singular spectrum, unrelated to CAD.
    q, _ = np.linalg.qr(np.random.default_rng(20261201).normal(size=(6, 6)))
    v, _ = np.linalg.qr(np.random.default_rng(12).normal(size=(7, 6)))
    spectrum = np.array([1., .8, .6, .4, .2, 1e-7])
    stress = q @ np.diag(spectrum) @ v.T
    target = q[:, -1]
    direct = rank_projection(stress, target, np.ones(6), rcond=1e-10)
    a32, w32 = stress.astype(np.float32), target.astype(np.float32)
    try:
        normal32 = a32.T @ np.linalg.solve(a32 @ a32.T, w32)
        normal_error = float(np.linalg.norm(stress @ normal32 - target))
    except np.linalg.LinAlgError:
        normal_error = None
    summary["synthetic_conditioning"] = {"declared_singular_values": spectrum,
                                         "condition_B": float(np.linalg.cond(stress)),
                                         "condition_BBt_float64": float(np.linalg.cond(stress @ stress.T)),
                                         "float32_normal_equation_residual": normal_error,
                                         "float64_svd_residual": float(np.linalg.norm(direct["residual"])),
                                         "rank_at_rcond_1e_6": rank_projection(stress, target, np.ones(6), 1e-6)["rank"]}
    (args.out / "study.json").write_text(json.dumps(summary, indent=2, default=serializable) + "\n")
    print(json.dumps({"single_failure_ranks": summary["single_failure_ranks"],
                      "corner_count": len(corners), "corners_uniform_scaled": summary["corners"]["uniform_unnecessarily_scaled"],
                      "worst_uniform_scale": summary["corners"]["worst"]["uniform_scale"],
                      "board_pr39_worst_gap": board_summary["pr39"]["largest_scale_gap"]["scale_gap"],
                      "board_pr84_worst_gap": board_summary["pr84"]["largest_scale_gap"]["scale_gap"],
                      "timing_identity": summary["timing_identity"],
                      "output": str(args.out / "study.json")}, indent=2, default=serializable))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", type=Path, required=True)
    parser.add_argument("--recovered-host", type=Path, required=True)
    parser.add_argument("--board", type=Path, required=True)
    parser.add_argument("--out", type=Path, default=Path(__file__).resolve().parent / "results")
    run(parser.parse_args())
