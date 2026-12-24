"""Parse a Bambu Studio 3MF (project or sliced .gcode.3mf) and build the 'expected plate':
each object's name, bounding box, true footprint (first-layer contact area) and full
top-down silhouette, in printer bed coordinates (mm). Also reads the per-object pick mask
and, if present, the sliced G-code object markers."""
import sys, json, re, zipfile, io
import xml.etree.ElementTree as ET
import numpy as np
from PIL import Image, ImageDraw

NS = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02",
      "p": "http://schemas.microsoft.com/3dmanufacturing/production/2015/06"}
BED = 256.0      # X1C bed, mm
RES = 10         # px per mm for footprint rasters


def mat(s):
    """3MF transform '[m00 m01 m02 m10 m11 m12 m20 m21 m22 m30 m31 m32]' -> 4x4 (row-vector convention)."""
    v = [float(t) for t in s.split()]
    M = np.eye(4)
    M[0, :3], M[1, :3], M[2, :3], M[3, :3] = v[0:3], v[3:6], v[6:9], v[9:12]
    return M


def load_meshes(z, path):
    root = ET.fromstring(z.read(path.lstrip("/")))
    out = {}
    for obj in root.iter(f"{{{NS['m']}}}object"):
        mesh = obj.find("m:mesh", NS)
        if mesh is None:
            continue
        V = np.array([[float(v.get(a)) for a in "xyz"] for v in mesh.find("m:vertices", NS)])
        T = np.array([[int(t.get(a)) for a in ("v1", "v2", "v3")] for t in mesh.find("m:triangles", NS)])
        out[obj.get("id")] = (V, T)
    return out


def world_meshes(z):
    root = ET.fromstring(z.read("3D/3dmodel.model"))
    objs = {o.get("id"): o for o in root.find("m:resources", NS)}
    cache, items = {}, []
    for it in root.find("m:build", NS):
        if it.get("printable", "1") == "0":
            continue
        B = mat(it.get("transform")) if it.get("transform") else np.eye(4)
        parts = []
        comps = objs[it.get("objectid")].find("m:components", NS)
        for c in comps:
            p = c.get(f"{{{NS['p']}}}path")
            if p not in cache:
                cache[p] = load_meshes(z, p)
            V, T = cache[p][c.get("objectid")]
            C = mat(c.get("transform")) if c.get("transform") else np.eye(4)
            Vh = np.c_[V, np.ones(len(V))] @ C @ B
            parts.append((Vh[:, :3], T))
        items.append(parts)
    return items


def raster(polys):
    """Fill triangles (list of Nx2 mm arrays) into a bed-sized mask."""
    im = Image.new("1", (int(BED * RES), int(BED * RES)), 0)
    d = ImageDraw.Draw(im)
    for P in polys:
        d.polygon([(x * RES, (BED - y) * RES) for x, y in P], fill=1)
    return np.array(im)


def footprints(parts):
    zmin = min(V[:, 2].min() for V, _ in parts)
    sil, contact = [], []
    for V, T in parts:
        for tri in T:
            P = V[tri]
            sil.append(P[:, :2])
            if (P[:, 2] < zmin + 0.25).all():          # face lying on the bed
                contact.append(P[:, :2])
    return zmin, raster(sil), raster(contact)


def gcode_objects(z):
    """Object labels and extents from sliced G-code, if this is a .gcode.3mf."""
    names = [n for n in z.namelist() if re.match(r"Metadata/plate_\d+\.gcode$", n)]
    if not names:
        return None
    g = z.read(names[0]).decode(errors="ignore")
    labels = re.findall(r"; start printing object, unique label id: (\d+)", g)
    return {"file": names[0], "lines": g.count("\n"), "object_label_ids": sorted(set(labels))}


def main(path, outdir):
    z = zipfile.ZipFile(path)
    plate = json.loads(z.read("Metadata/plate_1.json"))
    items = world_meshes(z)
    report = {"bed_type": plate.get("bed_type"), "objects": [], "gcode": gcode_objects(z)}

    overlay = Image.new("RGB", (int(BED * 2), int(BED * 2)), (235, 238, 241))
    d = ImageDraw.Draw(overlay)
    for gx in range(0, 257, 32):  # 32 mm grid
        d.line([(gx * 2, 0), (gx * 2, BED * 2)], fill=(210, 214, 218))
        d.line([(0, gx * 2), (BED * 2, gx * 2)], fill=(210, 214, 218))
    colors = [(232, 112, 42), (46, 125, 91), (59, 110, 165), (150, 70, 160), (200, 160, 30)]
    for i, (bobj, parts) in enumerate(zip(plate["bbox_objects"], items)):
        zmin, sil, con = footprints(parts)
        x0, y0, x1, y1 = bobj["bbox"]
        ys, xs = np.nonzero(con)
        rec = {"name": bobj["name"], "id": bobj["id"], "bbox_mm": [round(v, 2) for v in bobj["bbox"]],
               "bambu_area_mm2": round(bobj["area"], 1),
               "silhouette_area_mm2": round(sil.sum() / RES**2, 1),
               "contact_area_mm2": round(con.sum() / RES**2, 1),
               "contact_centroid_mm": [round(xs.mean() / RES, 2), round(BED - ys.mean() / RES, 2)] if len(xs) else None,
               "z_min_mm": round(zmin, 3)}
        report["objects"].append(rec)
        c = colors[i % len(colors)]
        small = Image.fromarray((sil * 255).astype(np.uint8)).resize(overlay.size)
        overlay.paste(Image.new("RGB", overlay.size, tuple(int(v * 0.45 + 255 * 0.55) for v in c)), mask=small)
        smallc = Image.fromarray((con * 255).astype(np.uint8)).resize(overlay.size)
        overlay.paste(Image.new("RGB", overlay.size, c), mask=smallc)
        d.rectangle([x0 * 2, (BED - y1) * 2, x1 * 2, (BED - y0) * 2], outline=c, width=2)
        d.text((x0 * 2 + 3, (BED - y1) * 2 - 12), f"#{i+1} id {bobj['id']}", fill=c)
    overlay.save(f"{outdir}/expected_plate.png")
    Image.open(io.BytesIO(z.read("Metadata/pick_1.png"))).save(f"{outdir}/pick_1.png")
    json.dump(report, open(f"{outdir}/expected_plate.json", "w"), indent=2)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
