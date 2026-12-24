"""Developer helper. Pillow is needed only to rebuild these committed PNGs."""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

assets = Path(__file__).resolve().parents[1] / "src/ur5_printer_cell/ur5_printer_cell/assets"
font_paths = [Path("C:/Windows/Fonts/segoeuib.ttf"),
              Path("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf")]
font_path = next((p for p in font_paths if p.is_file()), None)
if font_path is None:
    raise RuntimeError("Install a supported TrueType font to rebuild labels")
labels = {
    "walkthrough.png": ("UR5 FULL-CYCLE WALKTHROUGH", "SCRIPTED KINEMATICS | SYNTHETIC PRINT + VISION | CONTACT NOT VALIDATED"),
    "title.png": ("UR5 PRINTER-TENDING CELL", "DESIGN III  |  CONCEPT LAYOUT  |  VISION + GRASPING NOT VALIDATED"),
    "printer.png": ("X1C CONCEPT", "OPEN DOOR / FINISHED BUILD"),
    "rack.png": ("TWO-PLATE RACK", "A IN PRINTER / B READY"),
    "flex.png": ("FLEX + INSPECT", "CAMERA / PART RELEASE"),
    "clean.png": ("CLEAN", "PLATE REUSE"),
    "bins.png": ("SORTED PARTS", "FOUR DESTINATIONS"),
    "ur5.png": ("UR5", "6-AXIS ARM"),
    "rack_motion.png": ("TWO-PLATE RACK", "PLATE A / PLATE B"),
    "printer_motion.png": ("X1C CONCEPT", "SIMULATED PRINT JOBS"),
}
for phase, description in {
    'READY': 'READY TO RUN', 'BOOT': 'CHECK EMPTY PLATES',
    'DISPATCH': 'LOAD CLEAN PLATE', 'START': 'START SYNTHETIC PRINT',
    'WAIT_PRINT': 'PRINT / COOL / UNLOAD', 'INSPECT_FINISHED': 'INSPECT PART LABELS',
    'EJECT': 'FLEX PLATE / RELEASE PARTS', 'SORT': 'SORT PARTS INTO BINS',
    'VERIFY_CLEAR': 'VERIFY EMPTY PLATE', 'CLEAN': 'WIPE BUILD PLATE',
    'STORE': 'RETURN CLEAN PLATE', 'DONE': 'COMPLETE: 3 JOBS / 12 PARTS',
}.items():
    labels[f'phase_{phase}.png'] = (description, 'SCRIPTED PROCESS WALKTHROUGH')
for filename, (title, subtitle) in labels.items():
    image = Image.new("RGB", (1400,260), "#14212d")
    draw = ImageDraw.Draw(image)
    draw.rectangle((0,0,18,259), fill="#25d2bd")
    size = 88
    while draw.textbbox((0,0),title,font=ImageFont.truetype(str(font_path),size))[2] > 1300:
        size -= 1
    draw.text((50,30),title,font=ImageFont.truetype(str(font_path),size),fill="#f1f5f9")
    size = 34
    while draw.textbbox((0,0),subtitle,font=ImageFont.truetype(str(font_path),size))[2] > 1300:
        size -= 1
    draw.text((50,160),subtitle,font=ImageFont.truetype(str(font_path),size),fill="#82d9d1")
    image.save(assets/filename)
print(f"Wrote {len(labels)} presentation label textures")
