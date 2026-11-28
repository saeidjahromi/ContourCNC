"""Rebuild the temporary ContourCNC contour-path icon (Pillow, build-time only)."""
from pathlib import Path
from PIL import Image, ImageDraw

root = Path(__file__).resolve().parents[1] / "resources"
paths = [([(188, 58), (72, 58), (48, 82), (48, 174), (72, 198), (188, 198)], "#38C8D8", 16),
         ([(176, 98), (94, 98), (86, 106), (86, 150), (94, 158), (176, 158)], "#E3EAF0", 12)]
svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 256 256">',
       '<rect x="8" y="8" width="240" height="240" rx="44" fill="#111C26"/>']
im = Image.new("RGBA", (1024, 1024))
d = ImageDraw.Draw(im)
d.rounded_rectangle((32, 32, 992, 992), 176, fill="#111C26")
for points, color, width in paths:
    svg.append(f'<polyline points="{" ".join(f"{x},{y}" for x,y in points)}" fill="none" stroke="{color}" stroke-width="{width}" stroke-linejoin="round" stroke-linecap="round"/>')
    d.line([(x*4,y*4) for x,y in points], fill=color, width=width*4, joint="curve")
    for x,y in points:
        r=width*2
        d.ellipse((x*4-r,y*4-r,x*4+r,y*4+r),fill=color)
d.ellipse((716,468,804,556),fill="#F0C27A")
svg += ['<circle cx="190" cy="128" r="11" fill="#F0C27A"/>', '</svg>']
(root / "contour.svg").write_text("\n".join(svg), encoding="utf-8")
im.resize((256,256),Image.Resampling.LANCZOS).save(root / "contour.png")
im.save(root / "contour.ico", sizes=[(16,16),(24,24),(32,32),(48,48),(64,64),(128,128),(256,256)])
