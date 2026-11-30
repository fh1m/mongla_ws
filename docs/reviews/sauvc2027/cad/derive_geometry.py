#!/usr/bin/env python3
"""Derive action-line geometry and ideal allocation from the final STEP inventory.

This is an offline engineering calculation, never a flight/vehicle configuration.
Input: extract_step.py outputs. Thrust signs are arbitrary CAD-positive signs.
All CAD geometry is mm; allocation lever arms are converted to metres.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.linalg import null_space
from scipy.optimize import linprog


def calculate(inv):
    parts = {p['id']: p for p in inv['parts']}
    def center(pid):
        b = parts[pid]['bbox_mm']
        return (np.asarray(b['min']) + b['max']) / 2
    origin = (center('part_18') + center('part_30')) / 2
    # Seven independent motor instances, with corresponding propeller instances.
    pairs = [('part_01','part_37'), ('part_03','part_17'),
             ('part_04','part_57'), ('part_07','part_70'),
             ('part_53','part_58'), ('part_54','part_08'),
             ('part_61','part_60')]
    thrusters, columns = [], []
    for motor,prop in pairs:
        p = parts[motor]
        candidates = [c for c in p['cylinders'] if abs(c['radius_mm'] - 13.9) < 1e-6]
        if len(candidates) != 1:
            raise ValueError(f'{motor}: expected unique main cylindrical motor surface')
        cy = candidates[0]
        axis = np.asarray(cy['axis_direction'], float)
        dominant = int(np.argmax(np.abs(axis)))
        if abs(abs(axis[dominant])-1) > 1e-9:
            raise ValueError('Export no longer has axis-aligned motors; inspect geometry')
        # Positive CAD unit axis is a bookkeeping convention, not motor polarity.
        direction = np.eye(3)[dominant]
        point = np.asarray(cy['axis_point_mm'], float)
        # Select closest point on the motor axis to the construction datum.
        point = point + axis * np.dot(origin-point,axis)
        arm = (point-origin)/1000
        # Check the propeller has an independently extracted coaxial cylinder.
        prop_cyls = parts[prop]['cylinders']
        residuals = []
        for c in prop_cyls:
            a = np.asarray(c['axis_direction'])
            q = np.asarray(c['axis_point_mm'])
            if abs(np.dot(a,axis)) > 1-1e-9:
                residuals.append(float(np.linalg.norm(np.cross(q-point,axis))))
        if not residuals or min(residuals) > .001:
            raise ValueError(f'{motor} and {prop} are not coaxial')
        column = np.r_[direction, np.cross(arm,direction)]
        columns.append(column)
        thrusters.append({'motor_instance':motor, 'propeller_instance':prop,
            'cad_axis':'XYZ'[dominant], 'positive_sign':'arbitrary CAD-positive force',
            'axis_point_nearest_datum_mm':point.tolist(), 'lever_arm_from_datum_m':arm.tolist(),
            'unit_direction_cad':direction.tolist(), 'allocation_column':column.tolist(),
            'motor_propeller_axis_residual_mm':min(residuals)})
    B = np.asarray(columns).T
    L = .25
    D = np.diag([1,1,1,1/L,1/L,1/L])
    weighted = D @ B
    sv = np.linalg.svd(weighted,compute_uv=False)
    failures = []
    for i,t in enumerate(thrusters):
        reduced = np.delete(B,i,axis=1)
        s = np.linalg.svd(D@reduced,compute_uv=False)
        failures.append({'removed_motor_instance':t['motor_instance'],
            'rank':int(np.linalg.matrix_rank(reduced,tol=1e-8)),
            'scaled_singular_values':s.tolist()})
    ideal_authority = []
    for k,name in enumerate(['Fx','Fy','Fz','Mx','My','Mz']):
        other = [i for i in range(6) if i != k]
        result = linprog(-B[k], A_eq=B[other], b_eq=np.zeros(5),
                         bounds=[(-1,1)]*7, method='highs')
        assert result.success
        # LP may choose a gratuitous cancelling nullspace force. Report the
        # minimum-norm feasible optimum instead; this remains an ideal toy bound.
        target=np.zeros(6);target[k]=-result.fun
        f0=np.linalg.pinv(B)@target
        n=null_space(B)[:,0]
        lo,hi=-np.inf,np.inf
        for v,ni in zip(f0,n):
            if abs(ni)>1e-10:
                limits=sorted(((-1-v)/ni,(1-v)/ni))
                lo=max(lo,limits[0]);hi=min(hi,limits[1])
        alpha=np.clip(0,lo,hi)
        forces=f0+alpha*n
        if np.max(np.abs(forces))>1+1e-7 or np.linalg.norm(B@forces-target)>1e-7:
            raise ValueError('Minimum-norm bounded authority verification failed')
        ideal_authority.append({'axis':name,'max_positive_pure_wrench':float(-result.fun),
            'unit':'N' if k<3 else 'N m','thruster_forces_N':forces.tolist(),
            'residual_other_axes':float(np.linalg.norm((B@forces)[other]))})
    # Useful geometry invariants for the report.
    side = [next(t for t in thrusters if t['motor_instance']==p) for p in ['part_04','part_61']]
    lateral = [next(t for t in thrusters if t['motor_instance']==p) for p in ['part_07','part_53']]
    end = [next(t for t in thrusters if t['motor_instance']==p) for p in ['part_03','part_54']]
    distances = {
      'side_Y_axis_spacing_X_mm':side[1]['axis_point_nearest_datum_mm'][0]-side[0]['axis_point_nearest_datum_mm'][0],
      'side_Y_axis_delta_Z_mm':side[1]['axis_point_nearest_datum_mm'][2]-side[0]['axis_point_nearest_datum_mm'][2],
      'side_Y_axis_midpoint_offset_X_mm':np.mean([t['axis_point_nearest_datum_mm'][0] for t in side])-origin[0],
      'end_Y_axis_spacing_Z_mm':end[1]['axis_point_nearest_datum_mm'][2]-end[0]['axis_point_nearest_datum_mm'][2],
      'transverse_X_axis_spacing_Z_mm':lateral[1]['axis_point_nearest_datum_mm'][2]-lateral[0]['axis_point_nearest_datum_mm'][2],
      'transverse_X_axis_offset_Y_mm':lateral[0]['axis_point_nearest_datum_mm'][1]-origin[1],
    }
    return {'input_sha256':inv['sha256'],'frame':'original CAD XYZ, right-handed',
        'datum_definition':'midpoint of bbox centres of part_18 and part_30; construction datum only, NOT CG or CB',
        'datum_origin_mm':origin.tolist(),'thrusters':thrusters,
        'wrench_order':['Fx','Fy','Fz','Mx','My','Mz'],
        'force_column_order':[t['motor_instance'] for t in thrusters],
        'B_cad_SI':B.tolist(),'rank':int(np.linalg.matrix_rank(B,tol=1e-8)),
        'nullspace':null_space(B).tolist(),'condition_scaling_length_m':L,
        'scaled_singular_values':sv.tolist(),'scaled_condition_number':float(sv.max()/sv.min()),
        'single_thruster_failures':failures,'ideal_symmetric_1N_per_thruster_authority':ideal_authority,
        'distances_mm':distances,
        'limitations':['No propeller reaction torque included; model requires bench identification.',
                      'No real thrust bounds, voltage dependence, actuator dynamics, CG, CB, hydrodynamic terms, physical body frame, or command polarities are inferred.',
                      'Rank and ideal LP authority do not certify closed-loop stability or bounded thrust feasibility on the built AUV.']}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--directory', type=Path, default=Path(__file__).resolve().parent)
    a=ap.parse_args()
    inv=json.loads((a.directory/'cad_inventory.json').read_text())
    data=calculate(inv)
    (a.directory/'thruster_geometry.json').write_text(json.dumps(data,indent=2)+'\n')
    with (a.directory/'thruster_action_lines.csv').open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['motor','propeller','CAD_axis','x_point_mm','y_point_mm','z_point_mm',
                         'rx_m','ry_m','rz_m','ux','uy','uz','Mx_per_N_m','My_per_N_m','Mz_per_N_m'])
        for t in data['thrusters']:
            writer.writerow([t['motor_instance'],t['propeller_instance'],t['cad_axis'],
                             *t['axis_point_nearest_datum_mm'],*t['lever_arm_from_datum_m'],
                             *t['allocation_column']])
    print(json.dumps({k:data[k] for k in ['datum_origin_mm','rank','scaled_singular_values',
                                        'scaled_condition_number','distances_mm','single_thruster_failures',
                                        'ideal_symmetric_1N_per_thruster_authority']},indent=2))


if __name__=='__main__': main()
