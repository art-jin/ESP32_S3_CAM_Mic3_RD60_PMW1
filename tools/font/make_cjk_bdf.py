#!/usr/bin/env python3
"""make_cjk_bdf.py — 用 macOS 系统 TTF 在指定像素尺寸以单色(FreeType 点阵)渲染，
生成 BDF（供 u8g2 bdfconv 转 u8g2 字库）。字集 = ASCII 32..126 + gb2312a.map 列表。

用法: python3 make_cjk_bdf.py <px> <out.bdf> [--font <ttc/ttf>] [--index N] [--preview <png>]
"""
import re, sys, argparse
from PIL import Image, ImageDraw, ImageFont

ap = argparse.ArgumentParser()
ap.add_argument('px', type=int); ap.add_argument('out')
ap.add_argument('--font', default='/System/Library/Fonts/Supplemental/Songti.ttc')
ap.add_argument('--index', type=int, default=0)
ap.add_argument('--map', default='/tmp/bdfconv/gb2312a.map')
ap.add_argument('--preview', default=None)
a = ap.parse_args()

font = ImageFont.truetype(a.font, a.px, index=a.index)
print("face:", font.getname(), "| px", a.px)
ascent, descent = font.getmetrics()

def parse_map(path):
    cps = set()
    txt = open(path, encoding='utf-8').read()
    txt = re.sub(r'#.*', '', txt)
    for tok in re.split(r'[,\s]+', txt):
        tok = tok.strip()
        if not tok: continue
        m = re.match(r'^\$([0-9A-Fa-f]+)$', tok)
        if m: cps.add(int(m.group(1), 16)); continue
        m = re.match(r'^(\d+)-(\d+)$', tok)
        if m: cps.update(range(int(m.group(1)), int(m.group(2)) + 1)); continue
        m = re.match(r'^(\d+)$', tok)
        if m: cps.add(int(m.group(1)))
    return cps

cps = parse_map(a.map)
cps.update(range(32, 127))
cps = sorted(c for c in cps if c >= 32)
print("codepoints:", len(cps))

W, H = a.px * 2, a.px * 2
glyphs = []
for cp in cps:
    ch = chr(cp)
    gray = Image.new('L', (W, H), 0)
    try:
        ImageDraw.Draw(gray).text((a.px // 2, 0), ch, font=font, fill=255)
    except Exception as e:
        continue
    img = gray.point(lambda v: 1 if v >= 128 else 0, mode='1')
    bb = img.getbbox()
    adv = int(round(font.getlength(ch)))
    ox = a.px // 2
    if bb is None:
        glyphs.append((cp, adv, 0, 0, 0, 0, [])); continue
    x0, y0, x1, y1 = bb
    w, h = x1 - x0, y1 - y0
    px = img.load()
    rows = []
    for y in range(y0, y1):
        bits = 0; rowbytes = bytearray((w + 7) // 8)
        for x in range(x0, x1):
            if px[x, y]:
                rowbytes[(x - x0) // 8] |= 0x80 >> ((x - x0) % 8)
        rows.append(bytes(rowbytes))
    glyphs.append((cp, adv, w, h, x0 - ox, ascent - y1, rows))  # yoff = top relative to baseline (baseline at y=ascent): yoff = ascent - y1

with open(a.out, 'w', encoding='utf-8') as f:
    f.write(f"STARTFONT 2.1\nFONT -songti-songti{a.px}-medium-r-normal--{a.px}-{a.px*72//96}-72-72-P--ISO10646-1\n")
    f.write("SIZE {px} 75 75\n".format(px=a.px))
    f.write(f"FONTBOUNDINGBOX {a.px} {a.px} 0 {-descent}\n")
    f.write("STARTPROPERTIES 2\n")
    f.write(f"FONT_ASCENT {ascent}\nFONT_DESCENT {descent}\n")
    f.write("ENDPROPERTIES\n")
    f.write(f"CHARS {len(glyphs)}\n")
    for cp, adv, w, h, xoff, yoff, rows in glyphs:
        f.write(f"STARTCHAR U{cp:04X}\nENCODING {cp}\nDWIDTH {adv} 0\nBBX {w} {h} {xoff} {yoff}\nBITMAP\n")
        for r in rows:
            f.write(r.hex().upper() + "\n")
        f.write("ENDCHAR\n")
    f.write("ENDFONT\n")
print("BDF written:", a.out, "glyphs", len(glyphs))

if a.preview:
    sample = "今天没有安排 08:00 吃降压药 社区医院复诊 机器人的A/B对账 近期待办 -5° 湿度67%"
    gray = Image.new('L', (900, 160), 255)
    d = ImageDraw.Draw(gray)
    d.text((10, 10), sample, font=font, fill=0)
    d.text((10, 60), sample, font=font, fill=0)
    d.text((10, 110), "安伴 今日待办 职场综合看板 2026年12月 冬月廿一 丙午年[马]", font=font, fill=0)
    gray.point(lambda v: 255 if v >= 128 else 0).save(a.preview)
    print("preview:", a.preview)
