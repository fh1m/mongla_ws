#!/usr/bin/env python3
"""Check actual CAD propeller/duct overlap; no manufacturing clearance inferred.

Read STEP, use the same assembly traversal order as extract_step.py, compare exact
cylindrical axes, then intersect actual solids at selected rotor angles. The STEP
contains custom assemblies labelled T200; this is not a commercial T200 assessment.
"""
import argparse
import json
from pathlib import Path
import cadquery as cq
import numpy as np
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_Label,TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_DocumentTool


def shapes_from_step(path):
    doc=TDocStd_Document(TCollection_ExtendedString('BinXCAF'))
    reader=STEPCAFControl_Reader();reader.SetNameMode(True)
    assert reader.ReadFile(str(path))==IFSelect_RetDone
    assert reader.Transfer(doc)
    tool=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots=TDF_LabelSequence();tool.GetFreeShapes(roots);shapes={}
    def walk(label,parent):
        ref=TDF_Label();isref=tool.GetReferredShape_s(label,ref)
        definition=ref if isref else label
        location=parent.Multiplied(tool.GetLocation_s(label))
        if tool.IsAssembly_s(definition):
            children=TDF_LabelSequence();tool.GetComponents_s(definition,children,False)
            for i in range(1,children.Length()+1):walk(children.Value(i),location)
        else:
            shape=tool.GetShape_s(definition)
            assert shape.Location().IsIdentity()
            shapes[f'part_{len(shapes)+1:02d}']=cq.Shape.cast(shape.Moved(location))
    for i in range(1,roots.Length()+1):walk(roots.Value(i),TopLoc_Location())
    return shapes


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('step',type=Path)
    ap.add_argument('--directory',type=Path,default=Path(__file__).resolve().parent)
    ap.add_argument('--angles',type=float,nargs='+',default=[0,90,180,270])
    a=ap.parse_args()
    inv=json.loads((a.directory/'cad_inventory.json').read_text())
    import hashlib
    assert hashlib.sha256(a.step.read_bytes()).hexdigest()==inv['sha256']
    parts={p['id']:p for p in inv['parts']}
    shapes=shapes_from_step(a.step)
    pairings=[('part_07','part_70','part_45'),('part_53','part_58','part_29'),
              ('part_03','part_17','part_32'),('part_54','part_08','part_67'),
              ('part_04','part_57','part_27'),('part_61','part_60','part_63'),
              ('part_01','part_37','part_43')]
    records=[]
    for motor,prop,duct in pairings:
        cy=next(c for c in parts[motor]['cylinders'] if abs(c['radius_mm']-13.9)<1e-6)
        origin=np.asarray(cy['axis_point_mm']);axis=np.asarray(cy['axis_direction'])
        bore=next(c for c in parts[duct]['cylinders'] if abs(c['radius_mm']-39)<1e-6)
        b_axis=np.asarray(bore['axis_direction']);b_origin=np.asarray(bore['axis_point_mm'])
        assert abs(np.dot(axis,b_axis))>1-1e-9
        offset=float(np.linalg.norm(np.cross(origin-b_origin,axis)))
        radius=max(c['radius_mm'] for c in parts[prop]['cylinders'])
        result={'motor':motor,'propeller':prop,'duct':duct,'bore_radius_mm':bore['radius_mm'],
                'prop_tip_cylinder_radius_mm':radius,'axis_offset_mm':offset,
                'nominal_radial_envelope_clearance_mm':bore['radius_mm']-radius-offset,
                'input_propeller_valid':shapes[prop].isValid(),
                'input_duct_valid':shapes[duct].isValid(), 'angles':[]}
        for angle in a.angles:
            rotated=shapes[prop].rotate(tuple(origin),tuple(origin+axis),angle)
            common=rotated.intersect(shapes[duct])
            volume=common.Volume() if common.Solids() else 0.
            result['angles'].append({'angle_deg':angle,'solid_intersection_volume_mm3':volume,
                'solid_count':len(common.Solids()),'intersection_valid':common.isValid(),
                'interpretation':'positive intersection' if volume>.01 else 'below 0.01 mm3 reporting threshold; numerical/tangency effects possible'})
            print(motor,prop,duct,'offset_mm',round(offset,6),'angle',angle,
                  'intersection_mm3',round(volume,9),flush=True)
        if motor in ['part_07','part_53']:
            result['independent_boolean_order_check']=[]
            for angle in [0,90]:
                rotated=shapes[prop].rotate(tuple(origin),tuple(origin+axis),angle)
                reverse=shapes[duct].intersect(rotated,tol=1e-7)
                result['independent_boolean_order_check'].append({'angle_deg':angle,
                    'fuzzy_tolerance_mm':1e-7,'reversed_operand_volume_mm3':reverse.Volume() if reverse.Solids() else 0.,
                    'intersection_valid':reverse.isValid()})
        records.append(result)
    output={'input_sha256':inv['sha256'],'method':'Exact Open Cascade solid intersection at listed rotor angles; cylinder axes from BRep surfaces',
            'warning':'CAD interference evidence only. Does not establish as-built placement or actual manufactured propeller size. Zero at sampled angles does not guarantee full 360-degree clearance.',
            'pairings':records}
    (a.directory/'propeller_clearance.json').write_text(json.dumps(output,indent=2)+'\n')


if __name__=='__main__':main()
