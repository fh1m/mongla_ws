// Dump an Onshape assembly as exact, named, coloured meshes for step_to_glb.py --dump.
//
// Why this exists: Onshape's REST STEP export names every product '0' and folds
// a Part Studio's bodies into one, so step_to_glb.py, which finds the thrusters
// by part name, finds none in it (2026-12-22, both flat and nested exports).
// Onshape's own tessellation keeps the instance names, the body colours and
// the placements, and each body is closed: the mesh volume matches Onshape's
// exact volume to 0.16 % on every part of the final hull.
//
// Run it in the browser console of the assembly's tab while signed in to
// Onshape (it calls the same REST API the page does, as the signed-in user):
//
//     const blob = await aratiOnshapeDump();      // the assembly in the URL
//     // then save it: an <a download> link, or POST it to a local receiver
//
// Output: u32 header length | JSON header | float32 vertices (mm) |
// float32 normals | uint32 triangle indices. Everything is in the STEP axes
// step_to_glb.py and hull_geometry.yaml use: (x, y, z)_step = (x, z, -y)_onshape,
// z long with the stern at +z, y up. That map is a rotation, so winding holds.

async function aratiOnshapeDump(opts = {}) {
  const m = location.pathname.match(/documents\/(\w+)\/w\/(\w+)\/e\/(\w+)/);
  const [D, W, E] = [opts.document || m[1], opts.workspace || m[2], opts.element || m[3]];
  const chord = opts.chordMm ?? 0.1, angle = opts.angleRad ?? 0.15; // step_to_glb's defaults
  const get = (u) => fetch(u).then((r) => { if (!r.ok) throw new Error(`${r.status} ${u}`); return r.json(); });
  const asm = await get(`/api/assemblies/d/${D}/w/${W}/e/${E}`);
  const place = {};
  asm.rootAssembly.occurrences.forEach((o) => { place[o.path.join('/')] = o.transform; });
  // Onshape colours are sRGB; glTF base colours, and OpenCascade's, are linear.
  const lin = (c) => (c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4);
  const toStep = (x, y, z) => [x * 1000, z * 1000, -y * 1000];
  const P = [[1, 0, 0], [0, 0, 1], [0, -1, 0]];
  const cache = {}, instances = [], V = [], N = [], T = [];
  let nv = 0;
  for (const i of asm.rootAssembly.instances) {
    if (i.type !== 'Part') continue;
    const base = i.documentId === D ? `/api/partstudios/d/${D}/w/${W}/e/${i.elementId}`
      : `/api/partstudios/d/${i.documentId}/v/${i.documentVersion}/e/${i.elementId}`;
    const key = `${base}|${i.partId}`;
    if (!cache[key]) {
      cache[key] = await get(`${base}/tessellatedfaces?partId=${encodeURIComponent(i.partId)}` +
        `&chordTolerance=${chord / 1000}&angleTolerance=${angle}&outputVertexNormals=true&outputFacetNormals=false`);
    }
    const t = place[i.id];
    const R = [[t[0], t[1], t[2]], [t[4], t[5], t[6]], [t[8], t[9], t[10]]];
    const Rs = P.map((r) => [0, 1, 2].map((j) => [0, 1, 2].reduce((s, k) => s + r[k] *
      [0, 1, 2].reduce((u, q) => u + R[k][q] * P[j][q], 0), 0)));
    const prims = [];
    for (const body of cache[key]) {
      const rgba = Uint8Array.from(atob(body.color), (ch) => ch.charCodeAt(0));
      const rgb = [0, 1, 2].map((k) => +lin(rgba[k] / 255).toFixed(4));
      const v0 = nv, t0 = T.length;
      for (const f of body.faces) for (const fa of f.facets) {
        for (let q = 0; q < 3; q++) {
          const p = fa.vertices[q], n = fa.vertexNormals[q];
          const w = [0, 1, 2].map((r) => t[4 * r] * p[0] + t[4 * r + 1] * p[1] + t[4 * r + 2] * p[2] + t[4 * r + 3]);
          const wn = [0, 1, 2].map((r) => t[4 * r] * n[0] + t[4 * r + 1] * n[1] + t[4 * r + 2] * n[2]);
          V.push(...toStep(...w)); N.push(...toStep(...wn).map((x) => x / 1000)); T.push(nv++);
        }
      }
      prims.push({ rgb, vertex_offset: v0, vertices: nv - v0, index_offset: t0, indices: T.length - t0 });
    }
    instances.push({
      name: i.name.replace(/ <\d+>$/, ''), instance: i.name, partId: i.partId, documentId: i.documentId,
      origin_mm: toStep(t[3], t[7], t[11]).map((x) => +x.toFixed(4)),
      rotation: Rs.map((r) => r.map((x) => +x.toFixed(6))), prims,
    });
  }
  const header = new TextEncoder().encode(JSON.stringify({
    format: 'arati-onshape-dump 1', document: D, workspace: W, element: E,
    microversion: asm.rootAssembly.documentMicroversion || null, created: new Date().toISOString(),
    frame: 'STEP axes: z long (stern at +z), y up, x across; millimetres', chord_mm: chord, angle_rad: angle,
    instances,
  }));
  return new Blob([new Uint32Array([header.length]), header, new Float32Array(V), new Float32Array(N), new Uint32Array(T)]);
}
