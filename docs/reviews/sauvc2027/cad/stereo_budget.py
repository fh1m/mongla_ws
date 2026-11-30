#!/usr/bin/env python3
"""Transparent stereo/range/timing budget, with explicit hypothetical parameters.

No output establishes the DECXIN lens focal length or actual underwater accuracy.
Rectified pinhole equations are a local planning approximation. Validate the final
housing underwater; use refractive calibration when residuals are distance-dependent.
"""
import argparse
import csv
import json
from pathlib import Path
import numpy as np


def budget(f_px, width_px, sigma_d_px, baseline_m, ranges_m):
    z=np.asarray(ranges_m,dtype=float)
    d=f_px*baseline_m/z
    sigma_z=z*z*sigma_d_px/(f_px*baseline_m)
    overlap=np.maximum(0,1-d/width_px)
    return d,sigma_z,overlap


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',type=Path,default=Path(__file__).resolve().parent)
    ap.add_argument('--f-px',type=float,default=800.,help='HYPOTHETICAL rectified underwater focal length')
    ap.add_argument('--width-px',type=int,default=1280,help='HYPOTHETICAL rectified image width')
    ap.add_argument('--sigma-d-px',type=float,default=.5,help='HYPOTHETICAL random disparity standard deviation')
    a=ap.parse_args()
    if a.f_px<=0 or a.width_px<=0 or a.sigma_d_px<=0: raise ValueError('Parameters must be positive')
    a.out.mkdir(parents=True,exist_ok=True)
    baselines=[.12,.15,.18,.20,.24]
    ranges=[.5,1.,2.,3.,5.,8.,10.]
    rows=[]
    for b in baselines:
        d,s,o=budget(a.f_px,a.width_px,a.sigma_d_px,b,ranges)
        for z,di,si,oi in zip(ranges,d,s,o):
            rows.append(dict(baseline_m=b,range_m=z,disparity_px=float(di),
                sigma_range_random_disparity_only_m=float(si),
                central_plane_horizontal_overlap_fraction=float(oi)))
    with (a.out/'stereo_budget.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)
    # Image-motion upper budget at centre, v perpendicular to sight and angular
    # velocity aligned to produce horizontal flow. Additive magnitude is conservative.
    timing=[]
    for z in [1.,3.,5.]:
        v=.5;omega=np.deg2rad(20);flow=a.f_px*(omega+v/z)
        timing.append({'range_m':z,'v_transverse_m_per_s':v,'angular_speed_deg_per_s':20,
            'estimated_central_image_motion_px_per_s':flow,
            'max_exposure_midpoint_skew_s_for_0p25px_budget':.25/flow,
            'max_exposure_s_for_1px_blur_budget':1/flow})
    meta={'status':'Hypothetical planning example, not measured camera performance',
          'f_rectified_underwater_px':a.f_px,'image_width_px':a.width_px,
          'sigma_disparity_px':a.sigma_d_px,
          'baseline_candidates_m':baselines,
          'unmodelled_error':['calibration bias','baseline error','extrinsic drift','refraction',
                              'exposure timing uncertainty','motion blur','wrong correspondences',
                              'water scattering and visibility'],
          'timing_examples':timing,
          'required_baseline_m_for_5m_sigma0p1m':25*a.sigma_d_px/(a.f_px*.1),
          'required_baseline_m_for_5m_sigma0p05m':25*a.sigma_d_px/(a.f_px*.05)}
    (a.out/'stereo_budget_parameters.json').write_text(json.dumps(meta,indent=2)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size':11,'axes.spines.top':False,'axes.spines.right':False})
    fig,axes=plt.subplots(1,2,figsize=(12,4.4))
    zs=np.linspace(.5,10,300)
    for b in baselines:
        d,s,o=budget(a.f_px,a.width_px,a.sigma_d_px,b,zs)
        axes[0].plot(zs,100*s,label=f'{b*1000:g} mm')
        axes[1].plot(zs,100*o,label=f'{b*1000:g} mm')
    axes[0].set(xlabel='Target optical depth Z (m)',ylabel='Random range sigma from disparity only (cm)',ylim=(0,55))
    axes[1].set(xlabel='Target optical depth Z (m)',ylabel='Ideal central-plane horizontal overlap (%)',ylim=(65,100))
    for ax in axes: ax.grid(alpha=.2);ax.legend(title='Baseline',fontsize=9)
    fig.suptitle(f'Stereo planning example: f={a.f_px:g} px, width={a.width_px}, sigma_d={a.sigma_d_px:g} px\nActual lens, mode, housing and water calibration still required',fontsize=12)
    fig.tight_layout()
    fig.savefig(a.out/'stereo_baseline_tradeoff.png',dpi=180)
    print(json.dumps(meta,indent=2))


if __name__=='__main__':main()
