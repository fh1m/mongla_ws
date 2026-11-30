#!/usr/bin/env python3
"""Render measured STEP triangles in three orthographic CAD projections."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection

p=Path(__file__).resolve().parent
inv=json.loads((p/'cad_inventory.json').read_text())
data=json.loads((p/'thruster_geometry.json').read_text())
m=np.load(p/'cad_mesh.npz')
motors={t['motor_instance'] for t in data['thrusters']}
props={t['propeller_instance'] for t in data['thrusters']}
fig,axes=plt.subplots(1,3,figsize=(14,7),gridspec_kw={'width_ratios':[1,1,1.4]})
for ax,ij,ttl in zip(axes,[(0,2),(1,2),(0,1)],['CAD X–Z: long-axis plan','CAD Y–Z: long-axis side','CAD X–Y: end view']):
    for part in inv['parts']:
        pid=part['id'];v=m[pid+'_vertices'];tri=m[pid+'_triangles']
        # Project actual triangles; no inferred hull, camera, or fairing geometry.
        xy=v[tri][:,:,list(ij)]
        color='#ea9a27' if pid in props else '#c94d58' if pid in motors else '#77889c'
        alpha=.45 if pid in props or pid in motors else .025
        coll=PolyCollection(xy,closed=True,facecolors=color,edgecolors='none',alpha=alpha,rasterized=True)
        ax.add_collection(coll)
    for t in data['thrusters']:
        # Labels belong at the actual motor, not at the algebraically equivalent
        # closest point on its infinite action line (important for the Z motor).
        actual=next(p2 for p2 in inv['parts'] if p2['id']==t['motor_instance'])
        q=np.asarray(actual['geometric_centroid_mm']);d=np.asarray(t['unit_direction_cad'])
        ij2=list(ij);projected=q[ij2];direction=d[ij2]
        ax.scatter(*projected,s=20,color='#a21f2e',zorder=10)
        if ij!=(0,1) or t['motor_instance'] in ['part_04','part_61']:
            offset=(4,5)
            if ij==(1,2) and t['motor_instance']=='part_61':offset=(4,-12)
            ax.annotate(t['motor_instance'].replace('part_','M'),projected,xytext=offset,textcoords='offset points',fontsize=8,color='#8d1d29')
        if np.linalg.norm(direction)>.5:
            ax.arrow(*projected,*(22*direction),width=.5,head_width=5,color='#a21f2e',zorder=10,length_includes_head=True)
    ax.autoscale_view();ax.set_aspect('equal');ax.grid(alpha=.18)
    ax.set_xlabel('CAD '+ 'XYZ'[ij[0]]+' (mm)');ax.set_ylabel('CAD '+'XYZ'[ij[1]]+' (mm)');ax.set_title(ttl,fontsize=11)
fig.suptitle('Final Mongla CAD: seven motor / propeller pairs, including both side roll thrusters\nArrows are arbitrary CAD-positive bookkeeping signs; physical forward/up and ESC polarity are unassigned',fontsize=12)
fig.tight_layout(rect=(0,0,.99,.94))
fig.savefig(p/'cad_overview.png',dpi=180)
