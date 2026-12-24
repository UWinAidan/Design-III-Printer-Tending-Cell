"""Read a Bambu .gcode.3mf and rebuild each object's first-layer footprint from the actual
toolpaths, keyed by the same label IDs the printer uses for skip-object."""
import sys, re, json, math, zipfile, io
import numpy as np
from PIL import Image, ImageDraw

BED, RES = 256.0, 10  # mm, px/mm
num = re.compile(r"([XYZEIJF])(-?\d*\.?\d+)")


def main(path, outdir):
    z = zipfile.ZipFile(path)
    plate = json.loads(z.read("Metadata/plate_1.json"))
    info = z.read("Metadata/slice_info.config").decode()
    labels = {m.group(1): m.group(2) for m in re.finditer(r'identify_id="(\d+)" name="([^"]*)"', info)}
    g = z.read("Metadata/plate_1.gcode").decode(errors="ignore")
    head = dict(re.findall(r"^; (model label id|object max height|total estimated time|nozzle_diameter = )(.*)$", g, re.M))
    lw = float(re.search(r"; initial_layer_line_width = ([\d.]+)", g).group(1)) if re.search(r"; initial_layer_line_width = ([\d.]+)", g) else 0.6

    x = y = 0.0
    layer, obj = 0, None
    segs = {k: [] for k in labels}
    for line in g.splitlines():
        if line.startswith("; CHANGE_LAYER"):
            layer += 1
            if layer > 1:
                break
            continue
        m = re.match(r"; start printing object, unique label id: (\d+)", line)
        if m:
            obj = m.group(1); continue
        if line.startswith("; stop printing object"):
            obj = None; continue
        if not line or line[0] not in "G":
            continue
        cmd = line.split(";")[0].split()
        if not cmd or cmd[0] not in ("G0", "G1", "G2", "G3"):
            continue
        p = {k: float(v) for k, v in num.findall(line.split(";")[0])}
        nx, ny = p.get("X", x), p.get("Y", y)
        extruding = p.get("E", 0) > 0 and layer == 1 and obj in segs
        if extruding:
            if cmd[0] in ("G2", "G3") and "I" in p:
                cx, cy = x + p["I"], y + p.get("J", 0)
                a0, a1 = math.atan2(y - cy, x - cx), math.atan2(ny - cy, nx - cx)
                r = math.hypot(x - cx, y - cy)
                if cmd[0] == "G2" and a1 >= a0: a1 -= 2 * math.pi
                if cmd[0] == "G3" and a1 <= a0: a1 += 2 * math.pi
                n = max(2, int(abs(a1 - a0) * r / 0.5))
                pts = [(cx + r * math.cos(a0 + (a1 - a0) * t / n), cy + r * math.sin(a0 + (a1 - a0) * t / n)) for t in range(n + 1)]
            else:
                pts = [(x, y), (nx, ny)]
            segs[obj].append(pts)
        x, y = nx, ny

    W = int(BED * RES)
    report, colors = {"labels": labels, "header": head, "objects": []}, [(232, 112, 42), (46, 125, 91), (59, 110, 165), (150, 70, 160), (200, 160, 30)]
    overlay = Image.new("RGB", (512, 512), (235, 238, 241)); d2 = ImageDraw.Draw(overlay)
    for gx in range(0, 257, 32):
        d2.line([(gx * 2, 0), (gx * 2, 512)], fill=(210, 214, 218)); d2.line([(0, gx * 2), (512, gx * 2)], fill=(210, 214, 218))
    bboxes = {b["name"]: b for b in plate["bbox_objects"]}
    for i, (lid, name) in enumerate(labels.items()):
        im = Image.new("1", (W, W), 0); d = ImageDraw.Draw(im)
        for pts in segs[lid]:
            d.line([(px * RES, (BED - py) * RES) for px, py in pts], fill=1, width=max(1, round(lw * RES)))
        a = np.array(im); ys, xs = np.nonzero(a)
        gb = [xs.min() / RES, BED - ys.max() / RES, xs.max() / RES, BED - ys.min() / RES] if len(xs) else None
        bj = bboxes.get(name)
        report["objects"].append({
            "label_id": lid, "name": name, "first_layer_moves": len(segs[lid]),
            "first_layer_area_mm2": round(a.sum() / RES**2, 1),
            "gcode_bbox_mm": [round(v, 1) for v in gb] if gb else None,
            "plate_json_bbox_mm": [round(v, 1) for v in bj["bbox"]] if bj else None,
            "plate_json_area_mm2": round(bj["area"], 1) if bj else None})
        c = colors[i % len(colors)]
        overlay.paste(Image.new("RGB", (512, 512), c), mask=im.resize((512, 512)).convert("L").point(lambda v: 255 if v > 0 else 0))
        if bj:
            x0, y0, x1, y1 = bj["bbox"]; d2.rectangle([x0 * 2, (BED - y1) * 2, x1 * 2, (BED - y0) * 2], outline=c, width=2)
        if gb:
            d2.text((gb[0] * 2 + 2, (BED - gb[3]) * 2 - 12), f"{lid} {name[:18]}", fill=(30, 40, 48))
    overlay.save(f"{outdir}/gcode_first_layer.png")
    pick = Image.open(io.BytesIO(z.read("Metadata/pick_1.png"))).convert("RGBA")
    bg = Image.new("RGBA", pick.size, (255, 255, 255, 255)); bg.alpha_composite(pick)
    out = Image.new("RGB", (1044, 512), "white"); out.paste(overlay, (0, 0)); out.paste(bg.convert("RGB").resize((512, 512)), (532, 0))
    out.save(f"{outdir}/gcode_vs_pick.png")
    json.dump(report, open(f"{outdir}/gcode_plate.json", "w"), indent=2)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
