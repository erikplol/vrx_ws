"""Prepare a CAD GLB export for Gazebo.

  merge_glb.py in.glb out.glb [--cell METRES] [--keep-hidden] [--two-sided METRES]
                                [--drop PATTERN ...] [--only PATTERN ...]

PATTERN matches a top-level part's name: a substring, case-insensitive, or
the whole name when it starts with "=" (e.g. "=Boss-Extrude3" but not
"Boss-Extrude3[1]").

- bakes node transforms and drops non-triangle (line) primitives
- simplifies by vertex clustering: vertices are snapped to a --cell grid
  (default 0.006 m, or a third of a part's thinnest dimension if smaller,
  so thin parts keep their shape); vertices in a cell share one position
  (no cracks) and keep separate normals across hard edges; triangles that
  collapse are dropped. Large surfaces (hull,
  tubes, deck) are untouched; dense small parts (connectors, the life ring)
  shrink a lot. --cell 0 disables it.
- drops hidden parts: a part with >= 2000 triangles entirely inside the
  bounding box of a smaller, compact part (e.g. antenna elements inside a
  radome); each one is printed. --keep-hidden disables it.
- --drop PATTERN (repeatable) removes the matching parts, e.g. --drop
  velodyne when the sensor is drawn by the SDF at another position
- --only PATTERN (repeatable) keeps only the matching parts, e.g. to cut the
  moving PTZ pieces into their own meshes
- adds a back side to every CAD face larger than --two-sided (bounding-box
  diagonal, default 0.15 m; 0 = all faces): a reversed copy of its
  triangles with flipped normals. The export has many open single-sided
  sheets (cockpit side walls, inner transom) that Gazebo culls when seen
  from behind, so they vanish; Gazebo ignores glTF's doubleSided flag.
  Small faces are skipped: they are mostly closed solids and hold most of
  the triangles.
- merges everything into one primitive per material (few draw calls)
- fixes materials for Gazebo's renderer: a missing metallicFactor defaults
  to 1.0 in glTF, which Gazebo (no reflection map) draws as near-black, so
  it is set explicitly (0, or 0.5 for materials named "Metal"); roughness
  is raised to at least 0.4 so paint does not render as a mirror; pure
  black (0,0,0) becomes 0.04, the albedo of real black paint, so it shades
  instead of drawing as a flat silhouette; the KHR_materials_* extensions
  are dropped.
Coordinates are kept (glTF Y-up)."""
import json, struct, sys
import numpy as np
import argparse
ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
ap.add_argument('src'); ap.add_argument('dst')
ap.add_argument('--cell', type=float, default=0.006)
ap.add_argument('--two-sided', type=float, default=0.15)
ap.add_argument('--keep-hidden', action='store_true')
ap.add_argument('--drop', action='append', default=[])
ap.add_argument('--only', action='append', default=[])
A = ap.parse_args()
src, dst, CELL, TWO = A.src, A.dst, A.cell, A.two_sided
def matches(name, pats):
    n = str(name)
    return any(n.lower() == p[1:].lower() if p.startswith('=') else p.lower() in n.lower() for p in pats)
data = open(src, 'rb').read()
_, _, length = struct.unpack_from('<III', data, 0)
off = 12; js = binc = None
while off < length:
    clen, ctype = struct.unpack_from('<II', data, off); off += 8
    chunk = data[off:off+clen]; off += clen
    if ctype == 0x4E4F534A: js = json.loads(chunk)
    elif ctype == 0x004E4942: binc = chunk
CT = {5120: np.int8, 5121: np.uint8, 5122: np.int16, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}
NC = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}
def acc(i):
    a = js['accessors'][i]; bv = js['bufferViews'][a['bufferView']]
    n = NC[a['type']]; dt = np.dtype(CT[a['componentType']])
    start = bv.get('byteOffset', 0) + a.get('byteOffset', 0)
    stride = bv.get('byteStride', 0) or dt.itemsize * n
    if stride == dt.itemsize * n:
        out = np.frombuffer(binc, dtype=dt, count=n*a['count'], offset=start).reshape(-1, n)
    else:
        out = np.array([np.frombuffer(binc, dtype=dt, count=n, offset=start+k*stride) for k in range(a['count'])])
    out = out.astype(np.float64)
    if a.get('normalized'):
        out = out / np.iinfo(dt).max
    return out
def local(nd):
    if 'matrix' in nd: return np.array(nd['matrix']).reshape(4, 4).T
    T = np.eye(4); t = nd.get('translation', [0, 0, 0]); x, y, z, w = nd.get('rotation', [0, 0, 0, 1]); s = nd.get('scale', [1, 1, 1])
    R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    T[:3, :3] = R @ np.diag(s); T[:3, 3] = t; return T
groups = {}  # material -> list of (pos, nrm, idx)
dropped = 0
def vertex_normals(P, I):
    f = I.reshape(-1, 3); fn = np.cross(P[f[:, 1]] - P[f[:, 0]], P[f[:, 2]] - P[f[:, 0]])
    N = np.zeros_like(P)
    for k in range(3): np.add.at(N, f[:, k], fn)
    l = np.linalg.norm(N, axis=1, keepdims=True); l[l == 0] = 1
    return N / l
def cluster(P, N, I, size):
    """Vertex clustering on a grid of `size` metres: every vertex in a cell
    moves to the cell's mean position (one shared position per cell, so no
    cracks), and vertices in a cell are merged only when their normals fall
    in the same ~15 deg bucket (hard edges stay hard). Collapsed and
    duplicate triangles are dropped."""
    cell = np.floor(P / size).astype(np.int64)
    _, pinv = np.unique(cell, axis=0, return_inverse=True); pinv = pinv.ravel()
    kp = pinv.max() + 1
    cp = np.zeros((kp, 3)); np.add.at(cp, pinv, P)
    cp /= np.bincount(pinv, minlength=kp).astype(np.float64)[:, None]
    nb = np.round(N * 4).astype(np.int64)
    key = np.c_[pinv, nb]
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.ravel(); k = inv.max() + 1
    P2 = np.zeros((k, 3)); P2[inv] = cp[pinv]
    N2 = np.zeros((k, 3)); np.add.at(N2, inv, N)
    l = np.linalg.norm(N2, axis=1, keepdims=True); l[l == 0] = 1; N2 /= l
    f = inv[I.reshape(-1, 3)]
    # collapsed: two corners in the same position cell
    pf = pinv[I.reshape(-1, 3)]
    ok = (pf[:, 0] != pf[:, 1]) & (pf[:, 1] != pf[:, 2]) & (pf[:, 0] != pf[:, 2])
    f = f[ok]
    if len(f) == 0: return P2, N2, np.zeros(0, np.int64)
    # duplicates (same corners, same winding): canonical rotation
    r = np.argmin(f, axis=1)
    canon = np.stack([f[np.arange(len(f)), r], f[np.arange(len(f)), (r + 1) % 3], f[np.arange(len(f)), (r + 2) % 3]], 1)
    _, first = np.unique(canon, axis=0, return_index=True)
    f = f[np.sort(first)]
    used, remap = np.unique(f, return_inverse=True)
    return P2[used], N2[used], remap.reshape(-1).astype(np.int64)
src_tris = 0
two_sided = 0
def walk(i, M):
    global dropped
    nd = js['nodes'][i]; W = M @ local(nd)
    if 'mesh' in nd:
        for p in js['meshes'][nd['mesh']]['primitives']:
            if p.get('mode', 4) != 4: dropped += 1; continue
            global src_tris
            P = acc(p['attributes']['POSITION'])
            I = acc(p['indices']).astype(np.int64).ravel() if 'indices' in p else np.arange(len(P))
            src_tris += len(I) // 3
            P = (W[:3, :3] @ P.T).T + W[:3, 3]
            if 'NORMAL' in p['attributes']:
                Nm = np.linalg.inv(W[:3, :3]).T
                N = (Nm @ acc(p['attributes']['NORMAL']).T).T
                l = np.linalg.norm(N, axis=1, keepdims=True); l[l == 0] = 1; N /= l
            else:
                N = vertex_normals(P, I)
            if np.linalg.det(W[:3, :3]) < 0: I = I.reshape(-1, 3)[:, ::-1].ravel()
            # Cell per primitive (a CAD face): at most CELL and at most a
            # quarter of the face's size, so small details (logos, straps,
            # fasteners) keep their shape. Below 1 mm: leave it alone.
            if CELL > 0:
                size = min(CELL, np.linalg.norm(P.max(0) - P.min(0)) / 4)
                if size >= 0.001: P, N, I = cluster(P, N, I, size)
            if len(I) == 0: continue
            if np.linalg.norm(P.max(0) - P.min(0)) >= TWO:
                global two_sided
                n = len(P); two_sided += len(I) // 3
                P = np.vstack([P, P]); N = np.vstack([N, -N])
                I = np.concatenate([I, I.reshape(-1, 3)[:, ::-1].ravel() + n])
            groups.setdefault(p.get('material', -1), []).append((P, N, I))
    for c in nd.get('children', []): walk(c, W)
# Hidden parts: a part (root node) with >= 2000 triangles whose bounding box
# lies entirely inside the bounding box of a smaller part (diagonal < 0.6 m)
# with fewer triangles is internal detail, e.g. antenna elements inside a
# radome. Such parts are dropped and listed. --keep-hidden disables this.
def part_box(i, M=np.eye(4)):
    nd = js['nodes'][i]; W = M @ local(nd); mn = np.full(3, np.inf); mx = -mn; t = 0
    if 'mesh' in nd:
        for p in js['meshes'][nd['mesh']]['primitives']:
            if p.get('mode', 4) != 4: continue
            P = acc(p['attributes']['POSITION']); P = (W[:3, :3] @ P.T).T + W[:3, 3]
            mn = np.minimum(mn, P.min(0)); mx = np.maximum(mx, P.max(0))
            t += (js['accessors'][p['indices']]['count'] if 'indices' in p else len(P)) // 3
    for c in nd.get('children', []):
        a, b, u = part_box(c, W); mn = np.minimum(mn, a); mx = np.maximum(mx, b); t += u
    return mn, mx, t
roots = js['scenes'][js.get('scene', 0)]['nodes']
boxes = {r: part_box(r) for r in roots}
hidden = set()
if not A.keep_hidden:
    for r, (a, b, t) in boxes.items():
        if t < 2000 or not np.isfinite(a).all(): continue
        for c, (ca, cb, ct) in boxes.items():
            if c == r or not np.isfinite(ca).all(): continue
            if np.linalg.norm(cb - ca) < 0.6 and ct < t and (ca <= a).all() and (b <= cb).all():
                hidden.add(r)
                print(f"hidden: node {r} '{js['nodes'][r].get('name')}' ({t} tris) inside node {c} '{js['nodes'][c].get('name')}'")
                break
for r in roots:
    nm = js['nodes'][r].get('name', '')
    if matches(nm, A.drop):
        hidden.add(r); print(f"dropped: node {r} '{nm}' ({boxes[r][2]} tris)")
    elif A.only and not matches(nm, A.only):
        hidden.add(r)
    elif A.only:
        print(f"kept: node {r} '{nm}' ({boxes[r][2]} tris)")
for r in roots:
    if r not in hidden: walk(r, np.eye(4))

blob = bytearray(); views = []; accs = []; prims = []
def add(arr, target, comp, typ, minmax=False):
    while len(blob) % 4: blob.append(0)
    b = arr.tobytes(); views.append({'buffer': 0, 'byteOffset': len(blob), 'byteLength': len(b), 'target': target}); blob.extend(b)
    a = {'bufferView': len(views)-1, 'componentType': comp, 'count': len(arr), 'type': typ}
    if minmax: a['min'] = arr.min(0).tolist(); a['max'] = arr.max(0).tolist()
    accs.append(a); return len(accs)-1
used_mats = []
for mat, parts in groups.items():
    P = []; N = []; I = []; base = 0
    for p, n, i in parts: P.append(p); N.append(n); I.append(i + base); base += len(p)
    P = np.vstack(P).astype(np.float32); N = np.vstack(N).astype(np.float32); I = np.concatenate(I).astype(np.uint32)
    prim = {'attributes': {'POSITION': add(P, 34962, 5126, 'VEC3', True), 'NORMAL': add(N, 34962, 5126, 'VEC3')},
            'indices': add(I, 34963, 5125, 'SCALAR'), 'mode': 4}
    if mat >= 0: prim['material'] = mat; used_mats.append(mat)
    prims.append(prim)
mats = json.loads(json.dumps(js.get('materials', [])))
for m in mats:
    m.pop('extensions', None)
    pbr = m.setdefault('pbrMetallicRoughness', {})
    metal = 'metal' in str(m.get('name', '')).lower()
    if 'metallicFactor' not in pbr: pbr['metallicFactor'] = 0.5 if metal else 0.0
    pbr['roughnessFactor'] = max(pbr.get('roughnessFactor', 1.0), 0.4)
    c = pbr.get('baseColorFactor', [1, 1, 1, 1])
    if max(c[:3]) < 0.04:   # pure black reflects nothing: flat silhouette
        pbr['baseColorFactor'] = [0.04, 0.04, 0.04] + list(c[3:4] or [1.0])
js['materials'] = mats
out = {'asset': {'version': '2.0', 'generator': 'merge_glb.py (flattened from ' + src.split('/')[-1] + ')'},
       'scene': 0, 'scenes': [{'nodes': [0]}], 'nodes': [{'name': 'rbb_hull', 'mesh': 0}],
       'meshes': [{'name': 'rbb_hull', 'primitives': prims}],
       'materials': js.get('materials', []), 'accessors': accs, 'bufferViews': views,
       'buffers': [{'byteLength': len(blob)}]}
mats_json = json.dumps(out['materials'])
if 'textures' in mats_json or 'Texture' in mats_json:
    for k in ('textures', 'images', 'samplers'):
        if k in js: out[k] = js[k]
j = json.dumps(out, separators=(',', ':')).encode()
while len(j) % 4: j += b' '
while len(blob) % 4: blob.append(0)
total = 12 + 8 + len(j) + 8 + len(blob)
with open(dst, 'wb') as f:
    f.write(struct.pack('<III', 0x46546C67, 2, total))
    f.write(struct.pack('<II', len(j), 0x4E4F534A)); f.write(j)
    f.write(struct.pack('<II', len(blob), 0x004E4942)); f.write(blob)
ntri = sum(len(p[2]) for g in groups.values() for p in g) // 3
src_tris += sum(boxes[h][2] for h in hidden)
print(f"wrote {dst}: {len(prims)} primitives, {ntri} triangles (from {src_tris}, cell {CELL} m, {len(hidden)} parts dropped), "
      f"{two_sided} triangles given a back side, dropped {dropped} non-triangle primitives, {total/1e6:.1f} MB")
