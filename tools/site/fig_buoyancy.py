#!/usr/bin/env python3
"""Draw where Mongla's foam and ballast go, on the hull's own CAD.

    PYTHONNOUSERSITE=1 env -u PYTHONPATH ~/.venvs/cad/bin/python -I \\
        tools/site/fig_buoyancy.py Mongla.step [-o docs/imgs/readme/buoyancy.webp]

The hull is tessellated from the STEP in the frame of `hull_geometry.yaml`
(z the long axis, stern +z, y up, starboard +x), so the zones are drawn in
millimetres on the real geometry. Why each zone is where it is, is the water
record, not the CAD: the CAD carries no masses (measured-bars §125).
  - foam on the top deck, inside the tunnels' and roll pods' jets;
  - ballast on the skids, the lowest point;
  - the side slabs and the block under the stern removed: they sat low and in
    the aft vertical tunnel's and roll pods' jets (the first untethered video).
The foam lift is computed here from the slab and the panel's core density.
"""
import argparse
import io
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                       # noqa: E402
import numpy as np                                    # noqa: E402
import yaml                                           # noqa: E402
from matplotlib.collections import PolyCollection    # noqa: E402
from matplotlib.patches import Rectangle              # noqa: E402
from OCP.BRep import BRep_Tool                        # noqa: E402
from OCP.BRepMesh import BRepMesh_IncrementalMesh     # noqa: E402
from OCP.STEPControl import STEPControl_Reader        # noqa: E402
from OCP.TopAbs import TopAbs_FACE                    # noqa: E402
from OCP.TopExp import TopExp_Explorer                # noqa: E402
from OCP.TopLoc import TopLoc_Location                # noqa: E402
from OCP.TopoDS import TopoDS                         # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
GEOMETRY = ROOT / 'src' / 'mongla_control' / 'config' / 'hull_geometry.yaml'

# The foam slab: inside the vertical tunnels (z +-120) and between the roll pods'
# jets (x +-74), on the top deck (y 78 up). Rigid PU panel core, no skins.
SLAB_MM = (240.0, 148.0)
SLAB_THICK_MM = (40.0, 50.0)
FOAM_KG_M3 = 40.0          # PU sandwich-panel core, 36-43 kg/m3 by datasheets
WATER_KG_M3 = 997.0        # fresh pool water


def triangles(step: Path, origin_mm) -> np.ndarray:
    r = STEPControl_Reader()
    r.ReadFile(str(step))
    r.TransferRoots()
    shape = r.OneShape()
    BRepMesh_IncrementalMesh(shape, 2.0, False, 0.5, True)
    tris = []
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        face = TopoDS.Face_s(e.Current())
        loc = TopLoc_Location()
        t = BRep_Tool.Triangulation_s(face, loc)
        if t is not None:
            tr = loc.Transformation()
            p = np.array([[q.X(), q.Y(), q.Z()] for q in
                          (t.Node(i).Transformed(tr) for i in range(1, t.NbNodes() + 1))])
            for i in range(1, t.NbTriangles() + 1):
                a, b, c = t.Triangle(i).Get()
                tris.append(p[[a - 1, b - 1, c - 1]])
        e.Next()
    return np.array(tris, dtype=np.float32) - np.asarray(origin_mm, dtype=np.float32)


def draw(T: np.ndarray):
    BG='#0b0d10'; FG='#e8e6e1'; GRID='#2a2e35'; GREEN='#3ddc84'; RED='#ff3b30'; AMB='#ffb020'; BLUE='#5b8cff'
    fig=plt.figure(figsize=(18,11),facecolor=BG)
    def view(ax,h,v,title,flip_h=False):
        P=T[:,:,[h,v]]
        pc=PolyCollection(P,facecolors='#c9c5bd',edgecolors='none',alpha=0.05); ax.add_collection(pc)
        ax.set_facecolor(BG); ax.set_aspect('equal'); ax.tick_params(colors='#8a8f98',labelsize=8)
        for s in ax.spines.values(): s.set_color(GRID)
        ax.set_title(title,color=FG,fontsize=12,loc='left',family='monospace')
        ax.grid(color=GRID,lw=0.5)
        if flip_h: ax.invert_xaxis()
    def box(ax,x0,x1,y0,y1,c,label=None,hatch=None,ls='-'):
        ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,fill=hatch is None,facecolor=c,alpha=0.28 if hatch is None else 1,edgecolor=c,lw=2,hatch=hatch,ls=ls))
        if label: ax.text((x0+x1)/2,y1+6,label,color=c,ha='center',va='bottom',fontsize=9,family='monospace',weight='bold')
    # side view: z horizontal (bow -z on the left), y up
    ax=fig.add_axes([0.03,0.52,0.62,0.42]); view(ax,2,1,'SIDE  (from starboard; bow left, pusher/stern right)')
    ax.set_xlim(-380,380); ax.set_ylim(-150,190)
    ax.axhline(0,color=BLUE,lw=1,ls=':'); ax.text(-370,3,'hull axis',color=BLUE,fontsize=8,family='monospace')
    box(ax,-120,120,78,128,GREEN,'FOAM HERE: one flat slab on the top deck, centred on the balance point')
    box(ax,-100,95,-118,-98,AMB,'BALLAST HERE: lead strip along both skids, lowest point')
    box(ax,-95,95,-75,15,RED,None,hatch='//'); ax.text(0,-30,'REMOVE side slabs\n(they hang to skid level)',color=RED,ha='center',va='center',fontsize=9,family='monospace',weight='bold',bbox=dict(fc=BG,ec='none',alpha=0.7))
    box(ax,255,335,-140,-80,RED,None,hatch='//'); ax.text(295,-150,'REMOVE block\nunder the stern',color=RED,ha='center',va='top',fontsize=9,family='monospace',weight='bold')
    ax.annotate('',xy=(0,62),xytext=(0,8),arrowprops=dict(arrowstyle='->',color=GREEN,lw=2.5)); ax.text(8,30,'B goes up',color=GREEN,fontsize=9,family='monospace')
    ax.annotate('',xy=(-60,-95),xytext=(-60,-8),arrowprops=dict(arrowstyle='->',color=AMB,lw=2.5)); ax.text(-150,-62,'G goes down',color=AMB,fontsize=9,family='monospace',weight='bold')
    for zc in (258.5,-260.5): box(ax,zc-42,zc+42,-150,-65,BLUE,None,ls='--'); box(ax,zc-42,zc+42,65,150,BLUE,None,ls='--')
    ax.text(-260,108,'KEEP\nCLEAR\n(jets)',color=BLUE,ha='center',va='center',fontsize=8,family='monospace',weight='bold'); ax.text(258,108,'KEEP\nCLEAR\n(jets)',color=BLUE,ha='center',va='center',fontsize=8,family='monospace',weight='bold')
    ax.text(-180,170,'Goal: B clearly ABOVE G. Today G is above B: the hull is top-heavy submerged',color=FG,fontsize=9,family='monospace')
    # front view: x horizontal, y up
    ax=fig.add_axes([0.67,0.52,0.31,0.42]); view(ax,0,1,'FRONT  (from the bow; starboard right)')
    ax.set_xlim(-200,200); ax.set_ylim(-150,190)
    ax.axhline(0,color=BLUE,lw=1,ls=':')
    box(ax,-74,74,78,128,GREEN,'foam: inside x +-74 mm')
    box(ax,-92,-62,-118,-98,AMB); box(ax,62,92,-118,-98,AMB); ax.text(0,-135,'lead on both skids',color=AMB,ha='center',fontsize=9,family='monospace',weight='bold')
    box(ax,-120,-90,-75,15,RED,None,hatch='//'); box(ax,90,120,-75,15,RED,None,hatch='//')
    for xc in (-116,116): box(ax,xc-40,xc+40,26,110,BLUE,None,ls='--'); box(ax,xc-40,xc+40,-110,-26,BLUE,None,ls='--')
    ax.text(-185,-145,'KEEP CLEAR: roll-pod jets\n(today foam sits over them)',color=BLUE,fontsize=8,family='monospace',weight='bold')
    ax.text(0,150,'symmetric left/right',color=FG,ha='center',fontsize=9,family='monospace')
    # top view: z horizontal, x vertical
    ax=fig.add_axes([0.03,0.06,0.62,0.40]); view(ax,2,0,'TOP  (bow left; starboard down)')
    ax.set_xlim(-380,380); ax.set_ylim(-190,190); ax.invert_yaxis()
    box(ax,-120,120,-74,74,GREEN,None); ax.text(0,0,'top-deck foam\nfore-aft centred on the\nbalance point (trim: move it\n1-2 cm fore/aft until level)',color=GREEN,ha='center',va='center',fontsize=9,family='monospace',weight='bold')
    for x in (-77,77): box(ax,-100,95,x-12,x+12,AMB)

    litres = [SLAB_MM[0] * SLAB_MM[1] * h * 1e-6 for h in SLAB_THICK_MM]
    lift = [v * (WATER_KG_M3 - FOAM_KG_M3) / 1000.0 for v in litres]
    ax = fig.add_axes([0.665, 0.03, 0.33, 0.45])
    ax.axis('off')
    txt = ("WHY (the 2026-12-15 runs and the first untethered video)\n"
           "- Roll/pitch restoring fitted NEGATIVE at 0.2 m: G sits\n"
           "  above B. The foam sat low: slabs down both sides, a block\n"
           "  under the stern in the aft tunnel's jet, foam over the\n"
           "  roll pods' jets.\n"
           "- Net buoyancy is NOT settled: holding 0.2 m took +0.06\n"
           "  of heave upward, yet disarmed at 0.4 m it rose 10 cm/s.\n"
           "  Fix the top-heaviness first; trim the total in water.\n\n"
           f"MATERIAL: rigid PU foam panel, no skins (~{FOAM_KG_M3:.0f} kg/m3)\n"
           f"- Lifts {(WATER_KG_M3 - FOAM_KG_M3) / 1000:.2f} kg per litre submerged. Non-magnetic:\n"
           "  safe near the IMU and the heading reference.\n"
           "- Seal every cut face (epoxy or PU varnish): unsealed\n"
           "  closed-cell PU takes up ~3.6 % water by volume in 100 h.\n"
           "  Weigh it dry, and again after each session.\n"
           "- Spread loads with a plastic plate; nylon bolts or zip\n"
           "  ties. 0.3 m of water is 3 kPa against a compressive\n"
           "  strength of 130-250 kPa: it does not crush in a pool.\n\n"
           "HOW MUCH\n"
           f"- Top slab {SLAB_MM[0]:.0f} x {SLAB_MM[1]:.0f} mm x {SLAB_THICK_MM[0]:.0f}-{SLAB_THICK_MM[1]:.0f} mm = "
           f"{litres[0]:.1f}-{litres[1]:.1f} L,\n"
           f"  {lift[0]:.2f}-{lift[1]:.2f} kg of lift. Start with the lift taken off the\n"
           "  sides and stern; trim from there.\n"
           "- Lead on the skids in 100 g steps until test 1 passes,\n"
           "  then shave top foam until slightly positive at depth.\n\n"
           "CHECK IN WATER (the CAD has no masses)\n"
           "1 Disarmed, held under: tilt 20 deg, let go. It must swing\n"
           "  back level, not flop over.\n"
           "2 DEPTH_HOLD at 0.3 m: heave trim near zero, roll and pitch\n"
           "  outputs near zero (srot_replay.py --review).\n"
           "3 Zero depth floating untouched.")
    ax.text(0, 1, txt, color=FG, fontsize=8.3, family='monospace', va='top')
    fig.text(0.03, 0.975, 'MONGLA - where the buoyancy goes', color=FG, fontsize=16,
             family='monospace', weight='bold')
    fig.text(0.40, 0.977, 'CAD: Mongla.step, seven thrusters; green = foam, amber = ballast, '
             'red = remove, blue = keep the jets clear', color='#8a8f98', fontsize=9,
             family='monospace')
    return fig


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('step', type=Path)
    ap.add_argument('-o', '--out', type=Path, default=ROOT / 'docs' / 'imgs' / 'readme' / 'buoyancy.webp')
    a = ap.parse_args(argv)
    origin = yaml.safe_load(GEOMETRY.read_text())['frame']['origin_in_step_mm']
    fig = draw(triangles(a.step, origin))
    buf = io.BytesIO()
    fig.savefig(buf, dpi=110, facecolor=fig.get_facecolor(), format='png')
    from PIL import Image
    Image.open(buf).save(a.out, 'WEBP', quality=88, method=6)
    print(f'wrote {a.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
