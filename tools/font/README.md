# 自生成中文点阵字库（u8g2 格式）

u8g2 自带的中文（wqy）点阵只到 16px；7.5" XL 版式需要 20–24px 原生中文，用本目录的脚本从
macOS 系统 TTF 现渲染生成。定稿：**Hiragino Sans GB W6 22px** → `u8g2_font_hiragino22b_t_gb2312a`
（`main/fonts.c` 末尾，246KB，gb2312a 字集 4043 字形）。

## 流程（一次性，约 5 分钟）

```bash
# 0. bdfconv：从 u8g2 仓取 tools/font/bdfconv/*.c 本地编译（本机 gcc 即可）
mkdir -p /tmp/bdfconv && cd /tmp/bdfconv
B=https://raw.githubusercontent.com/olikraus/u8g2/master/tools/font
for f in main.c fd.c bdf_8x8.c bdf_font.c bdf_glyph.c bdf_kern.c bdf_map.c bdf_parser.c bdf_rle.c bdf_tga.c; do curl -sfLO $B/bdfconv/$f; done
curl -sfLO $B/build/gb2312a.map
gcc -O2 -o bdfconv main.c fd.c bdf_*.c

# 1. 渲染 BDF（Pillow，单色阈值二值化；--index 选字面：Hiragino 0=W3 2=W6，Songti 6=Regular 1=Bold）
python3 tools/font/make_cjk_bdf.py 22 /tmp/bdfconv/hiragino22b.bdf \
    --font '/System/Library/Fonts/Hiragino Sans GB.ttc' --index 2 \
    --map /tmp/bdfconv/gb2312a.map --preview /tmp/bdfconv/preview.png

# 2. 转 u8g2 数组（-b 0 与现有字库 BBX 模式一致；-f 1 = u8g2）
cd /tmp/bdfconv && ./bdfconv hiragino22b.bdf -b 0 -f 1 -M gb2312a.map \
    -n u8g2_font_hiragino22b_t_gb2312a -o hiragino22b.c

# 3. 追加到 main/fonts.c，fonts.h 加 extern
```

## 选型记录（2026-12-21，博士 7.5" dash 右栏，用户逐轮裁决）

| 轮次 | 方案 | 结论 |
|---|---|---|
| 1 | wqy16 1x（16px） | 太小、发虚 |
| 2 | wqy16 ×2（32px） | 与标题同大，不合适 |
| 3 | wqy16 3/2 有理缩放（24px） | 笔画 1/2px 交替，"很难看" |
| 4 | Songti SC Regular 22 原生 | 可接受但宋体细横发虚 |
| 5 | Hiragino Sans GB W3 22 原生 | 干净，但仍"不清晰" |
| **6** | **Hiragino Sans GB W6 22 原生** | **定稿**：2px 实笔画、22px 不粘连 |

对比图（本地产物，Hermes 仓 outputs/ 为 gitignored）：`../Hermes_ESP32_MQTT/outputs/font-candidates-dash-22px.png`、`font-candidates-bold.png`。
u8g2 解码按 BBX 偏移放置，ascent 由 BDF 决定（W6 22px 为 20）——行基线偏移据此设。
