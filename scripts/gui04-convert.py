#!/usr/bin/env python3
"""Deterministic conversion of the maintainer's binary CAD STL to rendering GLB."""
import argparse
import gzip
import hashlib
import json
import math
from pathlib import Path
import struct
from collections import defaultdict

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "assets/gui04/adele.stl.gz"
OUTPUT = ROOT / "crates/adele-web/web/public/models/adele.glb"
MANIFEST = ROOT / "assets/gui04/manifest.json"
SOURCE_SHA = "44f15aefd1ab8d5fc5dfbca63765c3542269fb746473add751c5d4f18c39b362"
PIVOT_Z_MM = -30.0
WELD_MM = 0.0001


def sha(data):
    return hashlib.sha256(data).hexdigest()


def read_stl(data):
    if len(data) < 84:
        raise ValueError("short STL")
    n, = struct.unpack_from("<I", data, 80)
    if n == 0 or len(data) != 84 + 50 * n:
        raise ValueError("invalid binary STL length")
    faces = []
    for nx, ny, nz, *payload in struct.iter_unpack("<12fH", data[84:]):
        vertices = tuple(tuple(payload[i:i+3]) for i in (0, 3, 6))
        if not all(math.isfinite(x) for v in vertices for x in v):
            raise ValueError("nonfinite vertex")
        a, b, c = vertices
        ab = [b[i]-a[i] for i in range(3)]
        ac = [c[i]-a[i] for i in range(3)]
        cross = [ab[1]*ac[2]-ab[2]*ac[1], ab[2]*ac[0]-ab[0]*ac[2], ab[0]*ac[1]-ab[1]*ac[0]]
        if not any(cross):
            raise ValueError("degenerate triangle")
        # Retain exact STL winding; the source normal is advisory. GLB clients
        # compute face normals from the transformed vertices.
        faces.append((vertices, payload[-1]))
    return faces


def partition(faces):
    parent = list(range(len(faces)))
    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    seen = {}
    for i, (vertices, _) in enumerate(faces):
        for v in vertices:
            key = tuple(round(x / WELD_MM) for x in v)
            j = seen.setdefault(key, i)
            a, b = root(i), root(j)
            if a != b:
                parent[a] = b
    islands = defaultdict(list)
    for i in range(len(faces)):
        islands[root(i)].append(i)
    groups = {"body": [], "wheel_left": [], "wheel_right": []}
    hubs = {}
    for component in islands.values():
        vertices = [v for i in component for v in faces[i][0]]
        low = [min(v[j] for v in vertices) for j in range(3)]
        high = [max(v[j] for v in vertices) for j in range(3)]
        # Wheels are isolated outer components, not motor housings.
        if (high[0] < -100 or low[0] > 100) and high[1]-low[1] > 89 and high[2]-low[2] > 89:
            name = "wheel_left" if high[0] < 0 else "wheel_right"
            if groups[name]:
                raise ValueError("ambiguous wheel components")
            # Verify lateral/vertical rim centre around CAD y=0, z=-30.
            radius = max(math.hypot(v[1], v[2]-PIVOT_Z_MM) for v in vertices)
            if abs(radius-45) > 0.001 or abs(low[1]+high[1]) > 0.01 or abs((low[2]+high[2])/2-PIVOT_Z_MM) > 0.01:
                raise ValueError("wheel rim not consistent with documented axle")
            hubs[name] = (low[0]+high[0])/2
        else:
            name = "body"
        groups[name].extend(component)
    if set(hubs) != {"wheel_left", "wheel_right"} or not groups["body"]:
        raise ValueError("required body/wheel separation missing")
    if abs(hubs["wheel_left"]+hubs["wheel_right"]) > 0.001:
        raise ValueError("asymmetric wheel mounting")
    return groups, hubs, len(islands)


def glb(faces, groups, hubs):
    # CAD +Y is forward (confirmed), +Z up, -X left.
    # Body = (CAD y, -CAD x, CAD z+30), scene = (body x, body z, -body y).
    # In metres, determinant +1; wheel vertices are local to their axle centre.
    data = bytearray()
    views, accessors, materials, meshes, nodes = [], [], [], [], []
    palette = {}
    def append(blob, target, component, count, kind, low=None, high=None):
        data.extend(b"\0" * (-len(data) % 4))
        index = len(views)
        views.append(dict(buffer=0, byteOffset=len(data), byteLength=len(blob), target=target))
        data.extend(blob)
        a = dict(bufferView=index, componentType=component, count=count, type=kind)
        if low is not None:
            a.update(min=low, max=high)
        accessors.append(a)
        return len(accessors)-1
    def material(attr):
        if attr not in palette:
            # Magics/ATF binary STL header COLOR=89 89 89 ff, per-facet
            # 5-bit RGB in low bits when bit 15 is clear.
            rgb = [137/255]*3 if attr & 0x8000 else [(attr >> shift & 31)/31 for shift in (0,5,10)]
            # STL channel values interpreted as sRGB; glTF factors are linear.
            linear = [x/12.92 if x <= .04045 else ((x+.055)/1.055)**2.4 for x in rgb]
            palette[attr] = len(materials)
            materials.append(dict(name=f"STL_{attr:04x}", pbrMetallicRoughness=dict(baseColorFactor=[*linear,1], metallicFactor=0, roughnessFactor=.8), doubleSided=True))
        return palette[attr]
    for name in ("body", "wheel_left", "wheel_right"):
        hub = hubs.get(name, 0)
        by_attr = defaultdict(list)
        for i in sorted(groups[name]):
            vertices, attr = faces[i]
            by_attr[attr].append(vertices)
        primitives = []
        for attr, triangles in sorted(by_attr.items()):
            positions, indices, lookup = [], [], {}
            for vertices in triangles:
                for x,y,z in vertices:
                    # Round to float32 before indexing and computing bounds.
                    pos = struct.unpack("<3f", struct.pack("<3f", y/1000,(z-PIVOT_Z_MM)/1000,(x-hub)/1000))
                    idx = lookup.get(pos)
                    if idx is None:
                        idx = len(positions)
                        lookup[pos] = idx
                        positions.append(pos)
                    indices.append(idx)
            pos_blob = b"".join(struct.pack("<3f",*v) for v in positions)
            low = [min(v[i] for v in positions) for i in range(3)]
            high = [max(v[i] for v in positions) for i in range(3)]
            p = append(pos_blob,34962,5126,len(positions),"VEC3",low,high)
            fmt, typ = ("H",5123) if len(positions)<=65536 else ("I",5125)
            idx = append(struct.pack("<"+fmt*len(indices),*indices),34963,typ,len(indices),"SCALAR", [min(indices)], [max(indices)])
            primitives.append(dict(attributes=dict(POSITION=p),indices=idx,material=material(attr),mode=4))
        meshes.append(dict(name=name,primitives=primitives))
        node = dict(name=name,mesh=len(meshes)-1)
        if name != "body":
            node["translation"] = [0,0,hub/1000]
        nodes.append(node)
    data.extend(b"\0"*(-len(data)%4))
    doc = dict(asset=dict(version="2.0",generator="adele GUI-04 deterministic STL converter"),
               scene=0,scenes=[dict(nodes=[0,1,2])],nodes=nodes,meshes=meshes,materials=materials,
               buffers=[dict(byteLength=len(data))],bufferViews=views,accessors=accessors)
    js = json.dumps(doc,ensure_ascii=True,separators=(",",":"),allow_nan=False).encode()
    js += b" "*(-len(js)%4)
    return struct.pack("<4sII",b"glTF",2,12+8+len(js)+8+len(data))+struct.pack("<I4s",len(js),b"JSON")+js+struct.pack("<I4s",len(data),b"BIN\0")+data


def generate():
    data = gzip.decompress(SOURCE.read_bytes())
    if sha(data) != SOURCE_SHA:
        raise ValueError("unexpected STL SHA-256")
    faces = read_stl(data)
    groups,hubs,components = partition(faces)
    result = glb(faces,groups,hubs)
    vertices = [v for face,_ in faces for v in face]
    manifest = dict(source="adele.stl",source_sha256=sha(data),source_bytes=len(data),
                    source_units="mm",mesh_triangles=len(faces),connected_components=components,
                    geometry_source="maintainer-provided tessellated STL; no retessellation",
                    cad_to_scene="(y, z+30, x)/1000",forward_cad_axis="+Y",axle_cad_mm=[0,0,PIVOT_Z_MM],
                    wheel_axle_cad_mm={name:[x,0,PIVOT_Z_MM] for name,x in hubs.items()},
                    cad_bounds_mm=[[min(v[i] for v in vertices) for i in range(3)],[max(v[i] for v in vertices) for i in range(3)]],
                    triangles_per_node={k:len(v) for k,v in groups.items()},glb_bytes=len(result),glb_sha256=sha(result))
    return result,(json.dumps(manifest,indent=2,sort_keys=True)+"\n").encode()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check",action="store_true")
    args = parser.parse_args()
    result,manifest = generate()
    if args.check:
        if OUTPUT.read_bytes() != result or MANIFEST.read_bytes() != manifest:
            raise SystemExit("GUI-04 asset/manifest differs from deterministic conversion")
        print("GUI-04 conversion reproducible")
    else:
        OUTPUT.parent.mkdir(parents=True,exist_ok=True)
        OUTPUT.write_bytes(result)
        MANIFEST.write_bytes(manifest)
        print(f"wrote {len(result)} byte GLB; {sha(result)}")

if __name__ == "__main__":
    main()
