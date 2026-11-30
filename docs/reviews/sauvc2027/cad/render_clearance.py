#!/usr/bin/env python3
"""Measured bore/rotor projections for the two misaligned transverse shafts."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from matplotlib.collections import PolyCollection

p=Path(__file__).resolve().parent
inv=json.loads((p/'cad_inventory.json').read_text())
parts={v['id']:v for v in inv['parts']}
mesh=np.load(p/'cad_mesh.npz')
checks=json.loads((p/'propeller_clearance.json').read_text())['pairings'][:2]
fig,axes=plt.subplots(1,2,figsize=(11,6.6))
for ax,c in zip(axes,checks):
    motor,prop,duct=[c[k] for k in ['motor','propeller','duct']]
    bore=next(a for a in parts[duct]['cylinders'] if abs(a['radius_mm']-39)<1e-6)
    shaft=next(a for a in parts[motor]['cylinders'] if abs(a['radius_mm']-13.9)<1e-6)
    bo=np.asarray(bore['axis_point_mm'])[[1,2]]
    so=np.asarray(shaft['axis_point_mm'])[[1,2]]-bo
    verts=mesh[prop+'_vertices'];tri=mesh[prop+'_triangles']
    xy=verts[tri][:,:,[1,2]]-bo
    ax.add_collection(PolyCollection(xy,facecolors='#eca43d',edgecolors='none',alpha=.3,rasterized=True))
    ax.add_patch(Circle((0,0),42,fill=False,color='#738297',lw=5,alpha=.3,label='Duct outside, radius 42 mm'))
    ax.add_patch(Circle((0,0),39,fill=False,color='#213b52',lw=2,label='Duct bore, radius 39 mm'))
    ax.add_patch(Circle(so,38.1,fill=False,color='#bc223d',lw=1.5,linestyle='--',label='Rotor swept tip radius 38.1 mm'))
    ax.scatter(0,0,marker='+',s=60,color='#213b52')
    ax.scatter(*so,s=20,color='#bc223d')
    ax.plot([0,so[0]],[0,so[1]],color='#bc223d',lw=1)
    ax.set(xlim=(-46,46),ylim=(-46,46),aspect='equal',xlabel='CAD Y from bore axis (mm)',ylabel='CAD Z from bore axis (mm)')
    ax.grid(alpha=.16)
    title=f'{motor} + {prop} within {duct}\nAxis offset {c["axis_offset_mm"]:.3f} mm; swept radial margin {c["nominal_radial_envelope_clearance_mm"]:.3f} mm'
    ax.set_title(title,fontsize=11)
    maxv=max(q['solid_intersection_volume_mm3'] for q in c['angles'])
    ax.text(.03,.03,f'Max sampled exact overlap: {maxv:.3f} mm³\nAngles sampled: 0°, 90°, 180°, 270°',transform=ax.transAxes,fontsize=9,bbox=dict(facecolor='white',alpha=.9,edgecolor='none'))
handles,labels=axes[0].get_legend_handles_labels()
fig.legend(handles,labels,loc='lower center',bbox_to_anchor=(.5,.02),ncol=3,fontsize=9)
fig.suptitle('Final CAD: transverse propeller clearance requires correction or as-built verification\nProjected circles show geometry; intersection volumes come from exact solids, independent of render mesh',fontsize=12)
fig.tight_layout(rect=(0,.15,1,.9))
fig.savefig(p/'transverse_propeller_clearance.png',dpi=180)
