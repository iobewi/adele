#!/usr/bin/env python3
"""Independent asset structural and triangle-coverage regression, stdlib only."""
import gzip
import json
from pathlib import Path
import struct
import unittest
from collections import defaultdict
import hashlib
import math

ROOT = Path(__file__).resolve().parents[1]
ASSET = ROOT / "crates/adele-web/web/public/models/adele.glb"


def parse_glb(raw):
    magic, version, size = struct.unpack_from("<4sII", raw)
    assert (magic, version, size) == (b"glTF", 2, len(raw))
    jsize, jtype = struct.unpack_from("<I4s", raw, 12)
    assert jtype == b"JSON" and jsize % 4 == 0
    j = json.loads(raw[20:20+jsize])
    bsize, btype = struct.unpack_from("<I4s", raw, 20+jsize)
    assert btype == b"BIN\0" and bsize == len(raw)-28-jsize
    return j, raw[28+jsize:]


class Geometry(unittest.TestCase):
    def test_numeric_palette_and_tread_track(self):
        stl = gzip.decompress((ROOT/"assets/gui04/adele.stl.gz").read_bytes())
        doc, _ = parse_glb(ASSET.read_bytes())
        facets = list(struct.iter_unpack("<12fH", stl[84:]))
        flags = {facet[-1] for facet in facets}
        materials = doc["materials"]
        self.assertEqual(len(materials), len(flags))
        self.assertEqual({m["name"] for m in materials}, {f"STL_{flag:04x}" for flag in flags})
        # The Magics format stores RGB in the low, middle and high 5-bit
        # fields; bit 15 requests the header's object colour.  GLB factors
        # use linear RGB, not the original encoded sRGB levels.
        color_offset = stl[:80].index(b"COLOR=") + len(b"COLOR=")
        object_rgb = tuple(c / 255 for c in stl[color_offset:color_offset+3])
        for material in materials:
            flag = int(material["name"][4:], 16)
            rgb = object_rgb if flag & 32768 else (
                (flag % 32)/31, ((flag//32) % 32)/31, ((flag//1024) % 32)/31)
            expected = tuple(c/12.92 if c <= .04045 else math.pow((c+.055)/1.055, 2.4) for c in rgb)
            factor = material["pbrMetallicRoughness"]["baseColorFactor"]
            self.assertEqual(len(factor), 4)
            self.assertIn(type(factor[3]), (float, int))
            self.assertEqual(factor[3], 1)
            for actual, want in zip(factor[:3], expected):
                self.assertIn(type(actual), (float, int))
                self.assertTrue(math.isfinite(actual) and 0 <= actual <= 1)
                self.assertAlmostEqual(actual, want, delta=1e-12)

        # The outside rim (radius 45 mm) defines the CAD tread, not the
        # midpoint of the full wheel mesh including its hub.
        tread = {-1: [], 1: []}
        for facet in facets:
            for i in (3, 6, 9):
                x, y, z = facet[i:i+3]
                if abs(x) > 100 and math.hypot(y, z+30) > 44.9:
                    tread[1 if x > 0 else -1].append(x)
        self.assertEqual((min(tread[-1]), max(tread[-1])), (-117, -110))
        self.assertEqual((min(tread[1]), max(tread[1])), (110, 117))
        centers = [(min(tread[sign])+max(tread[sign]))/2 for sign in (-1, 1)]
        self.assertEqual(centers[1]-centers[0], 227)

    def test_exact_triangle_coverage_and_pivots(self):
        raw = ASSET.read_bytes()
        manifest = json.loads((ROOT/"assets/gui04/manifest.json").read_text())
        stl = gzip.decompress((ROOT/"assets/gui04/adele.stl.gz").read_bytes())
        self.assertEqual(hashlib.sha256(stl).hexdigest(),
                         "44f15aefd1ab8d5fc5dfbca63765c3542269fb746473add751c5d4f18c39b362")
        self.assertEqual(hashlib.sha256(raw).hexdigest(), manifest["glb_sha256"])
        doc, buf = parse_glb(raw)
        self.assertEqual(doc["scenes"], [{"nodes": [0,1,2]}])
        self.assertEqual(doc["buffers"], [{"byteLength":len(buf)}])
        self.assertEqual(len(doc["nodes"]),3)
        source = [(f[3:12],f[-1]) for f in struct.iter_unpack("<12fH",stl[84:])]
        self.assertEqual(len(source),134244)
        used = set()
        world_bounds = [[],[],[]]
        for node, name, hub, count in zip(doc["nodes"],("body","wheel_left","wheel_right"),(0,-109.75,109.75),(102460,15892,15892)):
            self.assertEqual(node["name"],name)
            self.assertEqual(node.get("translation",[0,0,0]),[0,0,hub/1000])
            self.assertNotIn("rotation",node)
            self.assertNotIn("scale",node)
            mapping = defaultdict(list)
            # Directly reconstruct expected float32 local coordinates from the
            # original STL, independently of exporter membership/welding.
            for k,(face,color) in enumerate(source):
                if k in used:
                    continue
                vertices = tuple(struct.pack("<fff",face[i+1]/1000,(face[i+2]+30)/1000,(face[i]-hub)/1000) for i in (0,3,6))
                mapping[(vertices,color)].append(k)
            total = 0
            rad = 0
            for primitive in doc["meshes"][node["mesh"]]["primitives"]:
                self.assertEqual(primitive["mode"],4)
                material = doc["materials"][primitive["material"]]["name"]
                color = int(material.removeprefix("STL_"),16)
                pa = doc["accessors"][primitive["attributes"]["POSITION"]]
                ia = doc["accessors"][primitive["indices"]]
                pv,iv = doc["bufferViews"][pa["bufferView"]],doc["bufferViews"][ia["bufferView"]]
                self.assertEqual((pa["componentType"],pa["type"]),(5126,"VEC3"))
                self.assertEqual(ia["type"],"SCALAR")
                self.assertEqual(pv["byteLength"],pa["count"]*12)
                for view in (pv,iv):
                    self.assertEqual(view["byteOffset"]%4,0)
                    self.assertLessEqual(view["byteOffset"]+view["byteLength"],len(buf))
                off = pv["byteOffset"]
                vertices = [buf[off+12*i:off+12*i+12] for i in range(pa["count"])]
                points = [struct.unpack("<3f",v) for v in vertices]
                self.assertEqual(pa["min"],[min(p[i] for p in points) for i in range(3)])
                self.assertEqual(pa["max"],[max(p[i] for p in points) for i in range(3)])
                for x,y,z in points:
                    self.assertTrue(all(map(math.isfinite,(x,y,z))))
                    world_bounds[0].append(x);world_bounds[1].append(y);world_bounds[2].append(z+hub/1000)
                    rad = max(rad,math.hypot(x,y))
                    if name != "body":
                        self.assertLessEqual(abs(z),.008751)
                fmt = {5123:"<H",5125:"<I"}[ia["componentType"]]
                ix = [x[0] for x in struct.iter_unpack(fmt,buf[iv["byteOffset"]:iv["byteOffset"]+iv["byteLength"]])]
                self.assertEqual(ia["count"],len(ix))
                self.assertEqual(len(ix)%3,0)
                self.assertLess(max(ix),len(vertices))
                for i in range(0,len(ix),3):
                    key=(tuple(vertices[j] for j in ix[i:i+3]),color)
                    self.assertTrue(mapping.get(key),"GLB triangle/color missing from original STL")
                    used.add(mapping[key].pop())
                    total+=1
            self.assertEqual(total,count)
            if name != "body":
                self.assertAlmostEqual(rad,.045,places=7)
        self.assertEqual(len(used),len(source))
        for axis, expected in zip(world_bounds, ((-.044999340,.044999340),(-.044995941,.109400101),(-.1185,.1185))):
            self.assertAlmostEqual(min(axis),expected[0],places=7)
            self.assertAlmostEqual(max(axis),expected[1],places=7)


if __name__ == "__main__":
    unittest.main()
