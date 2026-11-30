#!/usr/bin/env python3
"""Extract AP242 assembly geometry with Open Cascade, preserving STEP coordinates.

Usage: python3 extract_step.py /path/Mongla.step --out /path/cad_audit
Requires cadquery (and its OCP binding), numpy and matplotlib.
Output coordinates and geometric measures are in millimetres, mm², mm³.
Geometric volumes/centroids are NOT masses or vehicle CoM/buoyancy claims.
"""
import argparse
import csv
import hashlib
import json
import re
from collections import Counter
from pathlib import Path

import cadquery as cq
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence, TDF_Tool
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool


def name(label):
    attr = TDataStd_Name()
    return attr.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), attr) else ''


def entry(label):
    text = TCollection_AsciiString()
    TDF_Tool.Entry_s(label, text)
    return text.ToCString()


def xyz(point):
    return [point.X(), point.Y(), point.Z()]


def matrix(location):
    tr = location.Transformation()
    return [[tr.Value(i, j) for j in range(1, 5)] for i in range(1, 4)] + [[0., 0., 0., 1.]]


def bbox(shape):
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, box, False, False)
    bounds = list(box.Get())
    return {'min': bounds[:3], 'max': bounds[3:], 'size': [bounds[i+3]-bounds[i] for i in range(3)]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('step', type=Path)
    parser.add_argument('--out', type=Path, default=Path('.'))
    parser.add_argument('--mesh-tolerance-mm', type=float, default=0.75)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    raw = args.step.read_bytes()
    text = raw.decode('utf-8', errors='replace')
    if 'SI_UNIT(.MILLI.,.METRE.)' not in text:
        raise ValueError('Expected the audited export length unit to be mm; inspect before proceeding')
    doc = TDocStd_Document(TCollection_ExtendedString('BinXCAF'))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    assert reader.ReadFile(str(args.step)) == IFSelect_RetDone
    assert reader.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    parts, meshes, assemblies = [], {}, []

    def walk(label, parent_location, path):
        referred = TDF_Label()
        is_reference = tool.GetReferredShape_s(label, referred)
        definition = referred if is_reference else label
        location = parent_location.Multiplied(tool.GetLocation_s(label))
        current_path = path + [f'{name(label)}@{entry(label)}']
        if tool.IsAssembly_s(definition):
            assemblies.append({'path': current_path, 'definition_entry': entry(definition), 'transform': matrix(location)})
            children = TDF_LabelSequence()
            tool.GetComponents_s(definition, children, False)
            for i in range(1, children.Length()+1):
                walk(children.Value(i), location, current_path)
            return
        local_shape = tool.GetShape_s(definition)
        # Referenced leaf definitions in this export have identity locations.
        # Refuse to silently compose a different export's transform twice.
        if not local_shape.Location().IsIdentity():
            raise ValueError(f'Unexpected definition location at {entry(definition)}; inspect transform chain')
        world_shape = local_shape.Moved(location)
        shape = cq.Shape.cast(world_shape)
        key = f'part_{len(parts)+1:02d}'
        cylinders = []
        for face_index, face in enumerate(shape.Faces()):
            surface = BRepAdaptor_Surface(TopoDS.Face_s(face.wrapped), True)
            if surface.GetType() == GeomAbs_Cylinder:
                cylinder = surface.Cylinder()
                axis = cylinder.Axis()
                origin = np.array(xyz(axis.Location()))
                direction = np.array(xyz(axis.Direction()))
                closest = origin - direction * np.dot(origin, direction)
                cylinders.append({'face_index': face_index, 'radius_mm': cylinder.Radius(),
                                  'axis_point_mm': origin.tolist(), 'axis_direction': direction.tolist(),
                                  'axis_closest_to_cad_origin_mm': closest.tolist(), 'face_area_mm2': face.Area()})
        part = {'id': key, 'name': name(definition), 'instance_name': name(label), 'instance_entry': entry(label),
                'definition_entry': entry(definition), 'path': current_path, 'transform': matrix(location),
                'bbox_mm': bbox(world_shape), 'solid_count': len(shape.Solids()), 'face_count': len(shape.Faces()),
                'geometric_volume_mm3': shape.Volume(), 'geometric_centroid_mm': list(shape.Center().toTuple()),
                'cylinders': cylinders}
        parts.append(part)
        vertices, triangles = shape.tessellate(args.mesh_tolerance_mm, 0.2)
        meshes[key+'_vertices'] = np.array([v.toTuple() for v in vertices], dtype=np.float32)
        meshes[key+'_triangles'] = np.array(triangles, dtype=np.int32)
        print(key, part['name'], 'bbox_mm', [round(v,3) for v in part['bbox_mm']['size']],
              'center_mm', [round(v,3) for v in part['geometric_centroid_mm']], flush=True)

    for i in range(1, roots.Length()+1):
        walk(roots.Value(i), TopLoc_Location(), [])
    root_bounds = [bbox(tool.GetShape_s(roots.Value(i))) for i in range(1,roots.Length()+1)]
    min_union = np.min([p['bbox_mm']['min'] for p in parts], axis=0)
    max_union = np.max([p['bbox_mm']['max'] for p in parts], axis=0)
    inventory = {
        'input_filename': args.step.name, 'sha256': hashlib.sha256(raw).hexdigest(), 'length_unit': 'mm',
        'schema': re.search(r"FILE_SCHEMA\s*\(\(('.*?)\)\);", text, re.S).group(1),
        'export_timestamp': re.search(r"/\* time_stamp \*/ '([^']+)'", text).group(1),
        'method': 'Open Cascade STEPCAF assembly traversal, AddOptimal bbox without triangulation or tolerance inflation',
        'warnings': ['Geometric centroid and solid volume are not vehicle CoM, dry mass, or displaced water volume.',
                     'CAD axes are preserved and do not establish the physical forward direction or command polarity.',
                     'Product names are CAD labels, not proof of fitted motor/propeller model or thrust coefficients.'],
        'root_count': roots.Length(), 'root_bounds_mm': root_bounds, 'assemblies': assemblies,
        'world_bounds_mm': {'min':min_union.tolist(),'max':max_union.tolist(),'size':(max_union-min_union).tolist()},
        'part_instance_count':len(parts), 'unique_definition_count':len(set(p['definition_entry'] for p in parts)),
        'solid_count':sum(p['solid_count'] for p in parts), 'name_counts':dict(Counter(p['name'] for p in parts)),
        'parts':parts}
    for i,b in enumerate(root_bounds):
        assert np.allclose(b['min'],min_union,atol=0.01) and np.allclose(b['max'],max_union,atol=0.01), 'Assembly placement/bbox mismatch'
    (args.out/'cad_inventory.json').write_text(json.dumps(inventory, indent=2)+'\n')
    np.savez_compressed(args.out/'cad_mesh.npz', **meshes)
    with (args.out/'cad_parts.csv').open('w',newline='') as output:
        writer = csv.writer(output)
        writer.writerow(['id','name','instance_entry','definition_entry','solid_count','x_min_mm','y_min_mm','z_min_mm','x_max_mm','y_max_mm','z_max_mm','volume_mm3'])
        for p in parts: writer.writerow([p['id'],p['name'],p['instance_entry'],p['definition_entry'],p['solid_count'],*p['bbox_mm']['min'],*p['bbox_mm']['max'],p['geometric_volume_mm3']])
    print('Inventory:', len(parts), 'instances;', inventory['solid_count'],'solids;', inventory['world_bounds_mm'])


if __name__ == '__main__': main()
