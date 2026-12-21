/* epd_pages.c — docs/74 M1 模式渲染器(排版升级版,用户 10-29 裁决:
 * 大字/图标/图例/3D麦状态)。
 * - 文本:wqy16 全量(16px),标题与天气主信息 2x 像素放大(32px)
 * - 天气页:图标(晴/云/雨 原语绘制,关键词匹配)+大字主行
 * - 药格:格内 早/中/晚(实心格反白),底部图例(黑=已服 红=漏服 空=待服)
 * - 状态页:含 3D 麦克风阵列状态
 * 像素/字体原语与 epd_calendar.c 同款,刻意各留一份静态拷贝。 */
#include "epd_pages.h"
#include "display_mode.h"
#include "epd.h"
#include "epd_calendar.h"
#include "fonts.h"
#include "lunar.h"
#include "u8g2_font.h"

#include <stdio.h>
#include <string.h>
#include <time.h>

#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "evlog.h"
#include "mode_manager.h"
#include "mqtt_publisher.h"
#include "radar.h"
#include "status.h"

#define CLR_BLACK 0
#define CLR_RED   1
#define CLR_WHITE 2
#define U_BLACK  0x0000
#define U_RED    0xF800
#define U_WHITE  0xFFFF

static uint8_t *g_bw, *g_red;
/* 放大绘制:v3 修正 — 缩放只作用于字形像素,原点 (g_ox,g_oy) 不缩放。
 * (旧实现把坐标一起乘,2x 文字实际画到 y*2 处出界=全裁空) */
static int g_snum = 1, g_sden = 1;   /* 有理数缩放 num/den（整数倍=原行为） */
static int g_ox = 0, g_oy = 0;

/* ---- 像素/文本原语 ---- */

static void set_pixel(int x, int y, int color)
{
    if (x < 0 || x >= epd_width() || y < 0 || y >= epd_height()) return;
    int idx = y * (epd_width() / 8) + x / 8;
    int bit = 7 - (x % 8);
    switch (color) {
    case CLR_BLACK: g_bw[idx] &= ~(1 << bit); g_red[idx] &= ~(1 << bit); break;
    case CLR_RED:   g_bw[idx] &= ~(1 << bit); g_red[idx] |=  (1 << bit); break;
    default:        g_bw[idx] |=  (1 << bit); g_red[idx] &= ~(1 << bit); break;
    }
}

static void fill_rect(int x0, int y0, int x1, int y1, int color)
{
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++)
            set_pixel(x, y, color);
}

static void frame_rect(int x0, int y0, int x1, int y1, int color, int t)
{
    fill_rect(x0, y0, x1, y0 + t - 1, color);
    fill_rect(x0, y1 - t + 1, x1, y1, color);
    fill_rect(x0, y0, x0 + t - 1, y1, color);
    fill_rect(x1 - t + 1, y0, x1, y1, color);
}

static void u8g2_draw_hv_line(u8g2_font_t *u, int16_t x, int16_t y,
                              int16_t len, uint8_t dir, uint16_t color)
{
    int c = (color == U_RED) ? CLR_RED
          : (color == U_WHITE) ? CLR_WHITE : CLR_BLACK;
    /* 有理数缩放(num/den)：字形像素 (fx,fy) 映射到画布块
     *   [ox + fx*num/den, ox + (fx+1)*num/den) × [oy + fy*num/den, oy + (fy+1)*num/den)
     * 整数倍时与原 scale×scale 块逐像素一致。3/2 用于 wqy16→24px（u8g2 的 wqy
     * 最大 16px、本机无 bdfconv 工具链；用户 12-21 要 24px：1.5 倍下笔画 1/2px
     * 交替略不匀，屏上可接受与否由用户判）。 */
    for (int i = 0; i < len; i++) {
        int fx = (dir == 0) ? x + i : x;
        int fy = (dir == 0) ? y : y + i;
        int x0 = g_ox + fx * g_snum / g_sden;
        int x1 = g_ox + (fx + 1) * g_snum / g_sden;
        int y0 = g_oy + fy * g_snum / g_sden;
        int y1 = g_oy + (fy + 1) * g_snum / g_sden;
        for (int py = y0; py < y1; py++)
            for (int px = x0; px < x1; px++)
                set_pixel(px, py, c);
    }
}

static uint16_t utf8_next(const char **s)
{
    const uint8_t *p = (const uint8_t *)*s;
    uint16_t cp;
    if (p[0] < 0x80) { cp = p[0]; *s += 1; }
    else if ((p[0] & 0xE0) == 0xC0) {
        cp = (uint16_t)((p[0] & 0x1F) << 6 | (p[1] & 0x3F)); *s += 2;
    } else {
        cp = (uint16_t)((p[0] & 0x0F) << 12 | (p[1] & 0x3F) << 6 | (p[2] & 0x3F));
        *s += 3;
    }
    return cp;
}

/* 放大绘制:font 的每个逻辑像素画 num/den 块(g_snum/g_sden 全局)。 */
static int16_t draw_text_r(u8g2_font_t *font, int16_t x, int16_t y,
                           const char *s, int num, int den)
{
    g_ox = x; g_oy = y; g_snum = num; g_sden = den;
    int16_t fx = 0, fy = 0;   /* 字形空间局部坐标(相对原点) */
    while (*s) {
        uint16_t cp = utf8_next(&s);
        fx += u8g2_DrawGlyph(font, fx, fy, cp);
    }
    g_snum = g_sden = 1;
    return x + fx * num / den;
}

static int16_t draw_text(u8g2_font_t *font, int16_t x, int16_t y,
                         const char *s, int scale)
{
    return draw_text_r(font, x, y, s, scale, 1);
}

static int text_w_r(u8g2_font_t *font, const char *s, int num, int den)
{
    int16_t w = 0;
    while (*s) {
        uint16_t cp = utf8_next(&s);
        w += u8g2_GetGlyphWidth(font, cp);
    }
    return w * num / den;
}

static int text_w(u8g2_font_t *font, const char *s, int scale)
{
    return text_w_r(font, s, scale, 1);
}

/* ---- 天气图标(原语绘制,关键词选择) ---- */

static void draw_icon_sun(int cx, int cy, int r, int color)
{
    for (int a = 0; a < 360; a += 4)
        fill_rect(cx + r * 0.66 * __builtin_cos(a * 3.14159 / 180) - 1,
                  cy + r * 0.66 * __builtin_sin(a * 3.14159 / 180) - 1,
                  cx + r * 0.66 * __builtin_cos(a * 3.14159 / 180) + 1,
                  cy + r * 0.66 * __builtin_sin(a * 3.14159 / 180) + 1, color);
    for (int a = 0; a < 360; a += 45) {
        double c = __builtin_cos(a * 3.14159 / 180), s = __builtin_sin(a * 3.14159 / 180);
        fill_rect(cx + r * 0.85 * c, cy + r * 0.85 * s,
                  cx + r * 1.25 * c, cy + r * 1.25 * s, color);
    }
}

static void draw_icon_cloud(int cx, int cy, int w, int color)
{
    int r = w / 5;
    fill_rect(cx - w / 2 + r, cy, cx + w / 2 - r, cy + r, color);
    for (int dx = -w / 2 + 2 * r; dx <= w / 2 - 2 * r; dx += r)
        for (int a = 0; a < 360; a += 6)
            fill_rect(cx + dx + r * 0.7 * __builtin_cos(a * 3.14159 / 180),
                      cy + r * 0.7 * __builtin_sin(a * 3.14159 / 180),
                      cx + dx + r * 0.7 * __builtin_cos(a * 3.14159 / 180) + 1,
                      cy + r * 0.7 * __builtin_sin(a * 3.14159 / 180) + 1, color);
}

/* k = 尺寸百分比(100 = 648×480 原尺寸; XL 7.5" 用 170)。 */
static void draw_weather_icon(const char *cond, int cx, int cy, int k)
{
    if (strstr(cond, "雨")) {
        draw_icon_cloud(cx, cy - 18 * k / 100, 72 * k / 100, CLR_BLACK);
        for (int i = -1; i <= 1; i++)
            fill_rect(cx + i * 16 * k / 100, cy + 2 * k / 100,
                      cx + i * 16 * k / 100 + 5 * k / 100, cy + 18 * k / 100, CLR_RED);
    } else if (strstr(cond, "雪")) {
        draw_icon_cloud(cx, cy - 18 * k / 100, 72 * k / 100, CLR_BLACK);
        for (int i = -1; i <= 1; i++)
            fill_rect(cx + i * 16 * k / 100, cy + 6 * k / 100,
                      cx + i * 16 * k / 100 + 4 * k / 100, cy + 10 * k / 100, CLR_RED);
    } else if (strstr(cond, "云") || strstr(cond, "阴")) {
        draw_icon_cloud(cx, cy - 8 * k / 100, 80 * k / 100, CLR_BLACK);
    } else {   /* 晴(默认) */
        draw_icon_sun(cx, cy, 26 * k / 100, CLR_RED);
    }
}

/* ---- 文本页骨架 ---- */

/* 标题栏按版式档：XL(7.5") 黑底白字 1x 16px 用户实录"太小看不清"(12-21)，
 * 加高到 52 并 ×2(32px)；SMALL/LARGE 维持用户 10 月裁决的窄栏 38/1x。 */
#define TITLE_H      (epd_tier() == EPD_TIER_XL ? 52 : 38)
#define TITLE_SCALE  (epd_tier() == EPD_TIER_XL ? 2 : 1)
#define BODY_SCALE   1
#define LINE_H       34

static void draw_title_bar(u8g2_font_t *font, const char *title)
{
    fill_rect(0, 0, epd_width() - 1, TITLE_H - 1, CLR_BLACK);
    u8g2_SetFont(font, u8g2_font_wqy16_t_gb2312a);
    u8g2_SetFontMode(font, 1);
    u8g2_SetForegroundColor(font, U_WHITE);
    draw_text(font, 12, TITLE_H - 9, title, TITLE_SCALE);
}

static void draw_body(u8g2_font_t *font, int x, int y, const char *s,
                      int scale, int red)
{
    u8g2_SetFont(font, u8g2_font_wqy16_t_gb2312a);
    u8g2_SetFontMode(font, 1);
    u8g2_SetBackgroundColor(font, U_WHITE);
    u8g2_SetForegroundColor(font, red ? U_RED : U_BLACK);
    draw_text(font, x, y, s, scale);
}

static void draw_lines_page(uint8_t *bw, uint8_t *red,
                            const char *title, const char *const *lines,
                            int n_lines, int hero_index)
{
    memset(bw, 0xFF, epd_buf_size());
    memset(red, 0x00, epd_buf_size());
    g_bw = bw; g_red = red;

    u8g2_font_t font;
    memset(&font, 0, sizeof(font));
    font.draw_hv_line = u8g2_draw_hv_line;

    draw_title_bar(&font, title);

    /* 5.83(epd_height()≥400): 消息块垂直居中(微偏上)而非顶部堆叠,
     * 且全部行 2x 字号——400×300 时顶部起排 1x 即可。
     * XL(7.5"): hero ×3(48px)/其余 ×2(32px), 行距 72/56, 左边距 32, 同样居中。 */
    bool large = (epd_tier() >= EPD_TIER_LARGE);
    const bool xl = (epd_tier() == EPD_TIER_XL);
    const int hero_h = xl ? 72 : 56, line_h = xl ? 56 : 56;
    int body_h = 0;
    for (int i = 0; i < n_lines; i++)
        body_h += large ? (i == hero_index ? hero_h : line_h)
                        : (i == hero_index ? 56 : LINE_H);
    int x = xl ? 32 : 24;
    int y = TITLE_H + 8;
    if (large) {
        int center_gap = (epd_height() - TITLE_H - body_h) / 2;
        if (center_gap > 0) y += center_gap - 12;   /* 微偏上(用户裁决) */
    }
    for (int i = 0; i < n_lines && y < epd_height() - 8; i++) {
        char buf[96];
        strncpy(buf, lines[i], sizeof(buf) - 1);
        buf[sizeof(buf) - 1] = '\0';
        if (i == hero_index) {
            draw_body(&font, x, y + 8, buf, xl ? 3 : 2, 1);
            y += hero_h;
        } else {
            draw_body(&font, x, y, buf, large ? 2 : BODY_SCALE, 0);
            y += large ? line_h : LINE_H;
        }
    }
}

/* 从 JSON 抽 lines[](或 items[]→行)进静态行缓冲 */
static int json_lines(const char *payload, const char *mode_name,
                      const char *items_key, char title[48],
                      char rows[12][96])
{
    int n = 0;
    title[0] = '\0';
    cJSON *root = cJSON_Parse(payload);
    if (root) {
        cJSON *obj = cJSON_GetObjectItem(root, mode_name);
        if (obj) {
            cJSON *t = cJSON_GetObjectItem(obj, "title");
            if (cJSON_IsString(t))
                snprintf(title, 48, "%s", t->valuestring);
        }
        const char *key = items_key ? items_key : "lines";
        cJSON *arr = cJSON_GetObjectItem(obj ? obj : root, key);
        if (cJSON_IsArray(arr)) {
            cJSON *it;
            cJSON_ArrayForEach(it, arr) {
                if (n >= 12) break;
                if (cJSON_IsString(it)) {
                    snprintf(rows[n], 96, "%s", it->valuestring);
                } else if (cJSON_IsObject(it)) {
                    cJSON *tm = cJSON_GetObjectItem(it, "time");
                    cJSON *tx = cJSON_GetObjectItem(it, "text");
                    cJSON *dn = cJSON_GetObjectItem(it, "done");
                    snprintf(rows[n], 96, "%s %s%s",
                             cJSON_IsString(tm) ? tm->valuestring : "  ",
                             cJSON_IsString(tx) ? tx->valuestring : "",
                             cJSON_IsTrue(dn) ? " [已毕]" : "");
                } else continue;
                n++;
            }
        }
        cJSON_Delete(root);
    }
    if (!title[0]) snprintf(title, 48, "%s", mode_name);
    return n;
}

static void render_lines_from_json(uint8_t *bw, uint8_t *red,
                                   const char *payload, const char *mode_name,
                                   const char *items_key, int hero_index)
{
    static char rows[12][96];
    static char title[48];
    const char *lines[12];
    int n = json_lines(payload, mode_name, items_key, title, rows);
    if (n == 0) strcpy(rows[n++], "(无内容)");
    for (int i = 0; i < n; i++) lines[i] = rows[i];

    /* 天气页专用排版 v3→v4:图标居中上区,主信息(2x红)整行居中于图标下,
     * 分隔线后为明细行 — 任何行宽都不会出界。
     * 5.83(≥400h)适配(2026-11-17): 垂直偏移改比例化 + 图标放大 + 行距拉伸。 */
    if (hero_index >= 0 && mode_name[0] == 'w' && n > 0) {
        memset(bw, 0xFF, epd_buf_size());
        memset(red, 0x00, epd_buf_size());
        g_bw = bw; g_red = red;
        u8g2_font_t font;
        memset(&font, 0, sizeof(font));
        font.draw_hv_line = u8g2_draw_hv_line;
        draw_title_bar(&font, title);

        bool large = (epd_tier() >= EPD_TIER_LARGE);
        /* XL(7.5" 880×528, 用户 12-21): 图标 170%、主行 ×3(48px)、分隔线下移、
         * 明细 ×2 以 56px 行距铺满——648 版式在此只剩左上角一小块。 */
        const bool xl = (epd_tier() == EPD_TIER_XL);
        int content_h = epd_height() - TITLE_H;

        draw_weather_icon(rows[0], epd_width() / 2,
                          xl ? TITLE_H + 96
                             : (large ? TITLE_H + content_h * 0.20
                                      : TITLE_H + 52),
                          xl ? 170 : 100);

        char cond[40];
        strncpy(cond, rows[0], sizeof(cond) - 1);
        cond[sizeof(cond) - 1] = 0;
        int cnt = 0;
        char *p = cond;
        while (*p && cnt < 12) { p += (*p & 0x80) ? 3 : 1; cnt++; }
        *p = 0;

        int hero_scale = xl ? 3 : 2;
        int hw = text_w(&font, cond, hero_scale);
        if (hw > epd_width() - 24) hero_scale = xl ? 2 : 1;
        hw = text_w(&font, cond, hero_scale);
        int hero_y = xl ? TITLE_H + 212
                        : (large ? TITLE_H + content_h * 0.42
                                 : TITLE_H + 148);
        draw_body(&font, (epd_width() - hw) / 2, hero_y, cond,
                  hero_scale, 1);

        int div_y = xl ? hero_y + 36 : (large ? hero_y + 28 : TITLE_H + 162);
        fill_rect(10, div_y, epd_width() - 10, div_y + 1, CLR_BLACK);

        /* 明细行:大屏拉伸行距铺满剩余空间(分隔线下留 2 字空隙防划过首行) */
        int detail_n = n - 1;
        if (detail_n < 1) detail_n = 1;
        int gap = xl ? 40 : 36;
        int avail_h = epd_height() - 10 - (div_y + gap);
        int lh = large ? avail_h / detail_n : LINE_H;
        if (lh > (xl ? 64 : 60)) lh = xl ? 64 : 60;
        if (lh < (xl ? 44 : LINE_H)) lh = xl ? 44 : LINE_H;
        int y = div_y + gap;
        for (int i = 1; i < n && y < epd_height() - 10; i++) {
            draw_body(&font, xl ? 32 : (large ? 24 : 14), y, rows[i],
                      large ? 2 : BODY_SCALE, 0);
            y += lh;
        }
        return;
    }
    draw_lines_page(bw, red, title, lines, n, hero_index);
}

/* ---- 状态页 v3:卡片表驱动,2×4 自适应网格(8 卡含舵机) ---- */

static void card_icon_clock(int cx, int cy)
{
    for (int a = 0; a < 360; a += 6)
        fill_rect(cx + 9 * __builtin_cos(a * 3.14159 / 180),
                  cy + 9 * __builtin_sin(a * 3.14159 / 180),
                  cx + 9 * __builtin_cos(a * 3.14159 / 180) + 1,
                  cy + 9 * __builtin_sin(a * 3.14159 / 180) + 1, CLR_BLACK);
    fill_rect(cx, cy, cx + 5, cy + 1, CLR_BLACK);
    fill_rect(cx, cy, cx, cy - 5, CLR_BLACK);
}

static void card_icon_mic(int cx, int cy)
{
    fill_rect(cx - 3, cy - 8, cx + 3, cy + 1, CLR_BLACK);
    fill_rect(cx - 6, cy + 1, cx + 6, cy + 2, CLR_BLACK);
    fill_rect(cx, cy + 3, cx + 1, cy + 5, CLR_BLACK);
    fill_rect(cx - 3, cy + 6, cx + 3, cy + 7, CLR_BLACK);
}

static void card_icon_wifi(int cx, int cy)
{
    for (int ring = 1; ring <= 3; ring++) {
        int r = ring * 4;
        for (int a = 200; a <= 340; a += 10)
            fill_rect(cx + r * __builtin_cos(a * 3.14159 / 180),
                      cy - r * __builtin_sin(a * 3.14159 / 180),
                      cx + r * __builtin_cos(a * 3.14159 / 180) + 1,
                      cy - r * __builtin_sin(a * 3.14159 / 180) + 1, CLR_BLACK);
    }
    fill_rect(cx - 1, cy - 1, cx + 1, cy + 1, CLR_BLACK);
}

static void card_icon_cloud(int cx, int cy)
{
    draw_icon_cloud(cx, cy, 22, CLR_BLACK);
}

static void card_icon_radar(int cx, int cy)
{
    for (int ring = 1; ring <= 2; ring++) {
        int r = ring * 5;
        for (int a = 0; a <= 90; a += 12)
            fill_rect(cx + r * __builtin_cos(a * 3.14159 / 180),
                      cy - r * __builtin_sin(a * 3.14159 / 180),
                      cx + r * __builtin_cos(a * 3.14159 / 180) + 1,
                      cy - r * __builtin_sin(a * 3.14159 / 180) + 1, CLR_BLACK);
    }
    fill_rect(cx, cy, cx + 7, cy - 5, CLR_BLACK);
    fill_rect(cx - 1, cy - 1, cx + 1, cy + 1, CLR_RED);
}

static void card_icon_servo(int cx, int cy)
{
    frame_rect(cx - 7, cy - 3, cx + 7, cy + 9, CLR_BLACK, 2);
    for (int a = 0; a < 360; a += 8)
        fill_rect(cx + 3 * __builtin_cos(a * 3.14159 / 180),
                  cy - 7 + 3 * __builtin_sin(a * 3.14159 / 180),
                  cx + 3 * __builtin_cos(a * 3.14159 / 180) + 1,
                  cy - 7 + 3 * __builtin_sin(a * 3.14159 / 180) + 1, CLR_BLACK);
    fill_rect(cx, cy - 7, cx + 8, cy - 6, CLR_RED);   /* 输出轴臂 */
}

static void card_icon_chip(int cx, int cy)
{
    frame_rect(cx - 6, cy - 5, cx + 6, cy + 5, CLR_BLACK, 2);
    fill_rect(cx - 2, cy - 1, cx + 2, cy + 1, CLR_BLACK);
    for (int i = -4; i <= 4; i += 4) {
        fill_rect(cx + i, cy - 8, cx + i + 1, cy - 6, CLR_BLACK);
        fill_rect(cx + i, cy + 6, cx + i + 1, cy + 8, CLR_BLACK);
    }
}

static void card_icon_info(int cx, int cy)
{
    for (int a = 0; a < 360; a += 8)
        fill_rect(cx + 8 * __builtin_cos(a * 3.14159 / 180),
                  cy + 8 * __builtin_sin(a * 3.14159 / 180),
                  cx + 8 * __builtin_cos(a * 3.14159 / 180) + 1,
                  cy + 8 * __builtin_sin(a * 3.14159 / 180) + 1, CLR_BLACK);
    fill_rect(cx, cy - 3, cx + 1, cy + 2, CLR_BLACK);
    fill_rect(cx, cy + 4, cx + 1, cy + 5, CLR_BLACK);
}

/* 卡片内容描述(表驱动) */
typedef struct {
    void (*icon)(int, int);
    const char *label;
    char value[40];
    char sub[48];
    bool alarm;
} status_card_t;

static void draw_card(u8g2_font_t *font, int x0, int y0, int w, int h,
                      const status_card_t *c)
{
    /* 5.83(≥400h): 标签/数值用 wqy16 2x(32px), 副标签 wqy16 1x(16px);
     * 垂直偏移改比例化填充大卡片; 图标偏移随卡片高度。 */
    bool large = (epd_tier() >= EPD_TIER_LARGE);
    int ts = large ? 2 : 1;

    if (c->alarm) frame_rect(x0, y0, x0 + w - 1, y0 + h - 1, CLR_RED, 4);
    else          frame_rect(x0, y0, x0 + w - 1, y0 + h - 1, CLR_BLACK, 2);
    c->icon(x0 + w / 2, y0 + (large ? h * 0.14 : 22));

    u8g2_SetBackgroundColor(font, U_WHITE);
    u8g2_SetFontMode(font, 1);
    u8g2_SetFont(font, large ? u8g2_font_wqy16_t_gb2312a
                             : u8g2_font_wqy12_t_gb2312a);
    u8g2_SetForegroundColor(font, U_BLACK);
    draw_text(font, x0 + (w - text_w(font, c->label, ts)) / 2,
              y0 + (large ? h * 0.32 : 48), c->label, ts);

    u8g2_SetForegroundColor(font, U_RED);
    u8g2_SetFont(font, large ? u8g2_font_wqy16_t_gb2312a
                             : u8g2_font_wqy12_t_gb2312a);
    char vlines[3][24];
    int nv = 0;
    {
        const char *p = c->value;
        vlines[0][0] = vlines[1][0] = vlines[2][0] = '\0';
        while (*p && nv < 3) {
            const char *dash = strchr(p, '-');
            size_t seg = dash ? (size_t)(dash - p + 1) : strlen(p);
            if (strlen(vlines[nv]) + seg > 13 && vlines[nv][0]) {
                if (++nv >= 3) break;
            }
            strncat(vlines[nv], p, seg);
            p += seg;
        }
        if (nv == 0) nv = 1;
    }
    int vts = large ? 2 : 1;
    if (strlen(vlines[0]) <= 13 && !vlines[1][0]) {
        int vw = text_w(font, c->value, vts);
        if (vw > w - 10) vts = 1;   /* 超宽降回 1x */
        vw = text_w(font, c->value, vts);
        draw_text(font, x0 + (w - vw) / 2,
                  y0 + (large ? h * 0.65 : h - 30), c->value, vts);
    } else {
        int ybase = y0 + (large ? h * 0.60 : h - 16 - 15 * nv);
        for (int i = 0; i <= nv && i < 3; i++) {
            if (!vlines[i][0]) break;
            int lw = text_w(font, vlines[i], large ? 1 : 1);
            draw_text(font, x0 + (w - lw) / 2,
                      ybase + i * (large ? 34 : 15), vlines[i], 1);
        }
    }
    /* XL: 卡片底注用 Hiragino W6 22px(1x wqy16 在 7.5" 上发虚, 用户 12-21) */
    u8g2_SetFont(font, (epd_tier() == EPD_TIER_XL) ? u8g2_font_hiragino22b_t_gb2312a
                             : (large ? u8g2_font_wqy16_t_gb2312a
                                      : u8g2_font_wqy12_t_gb2312a));
    u8g2_SetFontMode(font, 1);
    u8g2_SetForegroundColor(font, U_BLACK);
    draw_text(font, x0 + (w - text_w(font, c->sub, 1)) / 2,
              y0 + h - (epd_tier() == EPD_TIER_XL ? 8 : (large ? 14 : 10)), c->sub, 1);
}

static void render_status(uint8_t *bw, uint8_t *red)
{
    memset(bw, 0xFF, epd_buf_size());
    memset(red, 0x00, epd_buf_size());
    g_bw = bw; g_red = red;

    u8g2_font_t font;
    memset(&font, 0, sizeof(font));
    font.draw_hv_line = u8g2_draw_hv_line;
    extern char g_device_id[8];              /* main.c NVS 身份 */
    char stitle[40];
    snprintf(stitle, sizeof(stitle), "设备状态 · %s", g_device_id);
    draw_title_bar(&font, stitle);

    device_status_t st;
    status_get(&st);
    const esp_app_desc_t *app = esp_app_get_description();

    status_card_t cards[8];
    memset(cards, 0, sizeof(cards));

    cards[0].icon = card_icon_clock;
    cards[0].label = "运行";
    snprintf(cards[0].value, 40, "%ld 分",
             (long)(esp_timer_get_time() / 1000 / 60000));
    snprintf(cards[0].sub, 48, "第 %lu 次启动",
             (unsigned long)evlog_get_boot_count());

    cards[1].icon = card_icon_mic;
    cards[1].label = "3D麦克风";
    snprintf(cards[1].value, 40, "%.0f%%", st.confidence * 100);
    snprintf(cards[1].sub, 48, "方位 %+.0f°", st.azimuth);

    cards[2].icon = card_icon_wifi;
    cards[2].label = "WiFi";
    snprintf(cards[2].value, 40, "%s",
             st.wifi_connected ? "已连接" : "断开");
    snprintf(cards[2].sub, 48, "%s", st.ip[0] ? st.ip : "-");
    cards[2].alarm = !st.wifi_connected;

    cards[3].icon = card_icon_cloud;
    cards[3].label = "MQTT";
    snprintf(cards[3].value, 40, "%s",
             mqtt_publisher_is_connected() ? "在线" : "离线");
    snprintf(cards[3].sub, 48, "事件 %lu",
             (unsigned long)mqtt_publisher_seq());
    cards[3].alarm = !mqtt_publisher_is_connected();

    cards[4].icon = card_icon_radar;
    cards[4].label = "雷达";
    snprintf(cards[4].value, 40, "%s", radar_is_online() ? "在线" : "离线");
    snprintf(cards[4].sub, 48, "检测 %s",
             mode_manager_get_fall_detect() ? "开" : "关");
    cards[4].alarm = !radar_is_online();

    cards[5].icon = card_icon_servo;
    cards[5].label = "舵机";
    snprintf(cards[5].value, 40, "%+.0f°", st.servo_angle);
    snprintf(cards[5].sub, 48, "%s", st.servo_moving ? "转动中" : "静止");

    cards[6].icon = card_icon_chip;
    cards[6].label = "内存";
    snprintf(cards[6].value, 40, "%u KB",
             (unsigned)(xPortGetFreeHeapSize() / 1024));
    snprintf(cards[6].sub, 48, "低水位 %u KB",
             (unsigned)(xPortGetMinimumEverFreeHeapSize() / 1024));

    cards[7].icon = card_icon_info;
    cards[7].label = "固件";
    snprintf(cards[7].value, 40, "%s", app->version);
    snprintf(cards[7].sub, 48, "脖颈 RD60");

    int top = TITLE_H + 5;
    int gap = 5;
    int cols = 4, rows = 2;                    /* 8 卡 → 2×4 自适应 */
    int cw = (epd_width() - 12 - gap * (cols - 1)) / cols;
    int ch = (epd_height() - top - 6 - gap * (rows - 1)) / rows;
    for (int i = 0; i < 8; i++) {
        int r = i / cols, c = i % cols;
        draw_card(&font, 6 + c * (cw + gap), top + r * (ch + gap),
                  cw, ch, &cards[i]);
    }
}


/* ---- 药盒格 medgrid:格内早/中/晚 + 底部图例 ---- */

static void render_medgrid(uint8_t *bw, uint8_t *red, const char *payload)
{
    memset(bw, 0xFF, epd_buf_size());
    memset(red, 0x00, epd_buf_size());
    g_bw = bw; g_red = red;

    u8g2_font_t font;
    memset(&font, 0, sizeof(font));
    font.draw_hv_line = u8g2_draw_hv_line;
    u8g2_SetBackgroundColor(&font, U_WHITE);

    draw_title_bar(&font, "本周服药");

    /* 5.83(≥400h): 日期/槽位标签 2x(32px), 图例 2x, 格子自动放大无需改 */
    bool large = (epd_tier() >= EPD_TIER_LARGE);
    int ts = large ? 2 : 1;

    cJSON *root = cJSON_Parse(payload);
    cJSON *grid = root ? cJSON_GetObjectItem(root, "medgrid") : NULL;
    cJSON *days = cJSON_IsObject(grid) ? cJSON_GetObjectItem(grid, "days") : NULL;
    cJSON *today = cJSON_IsObject(grid) ? cJSON_GetObjectItem(grid, "today_idx") : NULL;
    int today_idx = cJSON_IsNumber(today) ? today->valueint : -1;

    static const char *slot_name[3] = {"早", "中", "晚"};
    int legend_h = large ? 40 : 24;
    int top = TITLE_H + (large ? 30 : 20);
    int bottom = epd_height() - legend_h - 4;
    int left = 6, right = epd_width() - 6;
    int colw = (right - left) / 7;
    int rowh = (bottom - top - (large ? 30 : 14)) / 3;

    for (int d = 0; d < 7; d++) {
        int cx0 = left + d * colw;
        const char *date = "";
        const char *slots[3] = {"", "", ""};
        cJSON *day = (cJSON_IsArray(days) && d < cJSON_GetArraySize(days))
                         ? cJSON_GetArrayItem(days, d) : NULL;
        if (cJSON_IsObject(day)) {
            cJSON *dt = cJSON_GetObjectItem(day, "date");
            if (cJSON_IsString(dt)) date = dt->valuestring;
            cJSON *sl = cJSON_GetObjectItem(day, "slots");
            if (cJSON_IsArray(sl))
                for (int s = 0; s < 3 && s < cJSON_GetArraySize(sl); s++) {
                    cJSON *e = cJSON_GetArrayItem(sl, s);
                    if (cJSON_IsString(e)) slots[s] = e->valuestring;
                }
        }
        /* 日期标签 */
        u8g2_SetFont(&font, u8g2_font_wqy16_t_gb2312a);
        u8g2_SetFontMode(&font, 1);
        u8g2_SetForegroundColor(&font, (d == today_idx) ? U_RED : U_BLACK);
        draw_text(&font, cx0 + 4, top + 12 * ts, date, ts);

        for (int s = 0; s < 3; s++) {
            int x0 = cx0 + 5, x1 = cx0 + colw - 6;
            int y0 = top + (large ? 26 : 18) + s * rowh, y1 = y0 + rowh - 5;
            int fg = CLR_WHITE, bg = CLR_WHITE;
            if (strcmp(slots[s], "taken") == 0) {
                fill_rect(x0, y0, x1, y1, CLR_BLACK); bg = CLR_BLACK;
            } else if (strcmp(slots[s], "missed") == 0) {
                fill_rect(x0, y0, x1, y1, CLR_RED); bg = CLR_RED;
            } else {
                frame_rect(x0, y0, x1, y1, CLR_BLACK, 2); bg = CLR_WHITE;
            }
            (void)fg; (void)bg;
            /* 格内早/中/晚:实心格反白 */
            u8g2_SetForegroundColor(&font,
                (bg == CLR_WHITE) ? U_BLACK : U_WHITE);
            int tw = text_w(&font, slot_name[s], ts);
            int cell_cx = (x0 + x1) / 2, cell_cy = (y0 + y1) / 2;
            draw_text(&font, cell_cx - tw / (2 * ts),
                      cell_cy + 7 * ts, slot_name[s], ts);
        }
        /* 今天整列红框高亮 */
        if (d == today_idx)
            frame_rect(cx0 + 2, top + 15, cx0 + colw - 3, bottom - 2, CLR_RED, 3);
    }

    /* 底部图例:■已服(黑) ■漏服(红) □待服(空心) */
    int ly = epd_height() - legend_h - 2;
    int lx = 10;
    static const char *legend[] = {"已服", "漏服", "待服"};
    int lcolor[] = {CLR_BLACK, CLR_RED, CLR_WHITE};
    /* XL: 图例字改 Hiragino W6 22px, 色块 18px */
    const bool xl = (epd_tier() == EPD_TIER_XL);
    const int lbox = xl ? 18 : 13, lbase = xl ? 18 : 13, lgap = xl ? 30 : 22;
    u8g2_SetFont(&font, xl ? u8g2_font_hiragino22b_t_gb2312a
                           : u8g2_font_wqy16_t_gb2312a);
    for (int i = 0; i < 3; i++) {
        if (lcolor[i] == CLR_WHITE) frame_rect(lx, ly, lx + lbox, ly + lbox, CLR_BLACK, 2);
        else fill_rect(lx, ly, lx + lbox, ly + lbox, lcolor[i]);
        u8g2_SetFontMode(&font, 1);
        u8g2_SetForegroundColor(&font, U_BLACK);
        draw_text(&font, lx + lbox + 5, ly + lbase, legend[i], 1);
        lx += lbox + 5 + text_w(&font, legend[i], 1) + lgap;
    }
    if (root) cJSON_Delete(root);
}

/* ---- calendar_overlay:月历 + 待办框线/节假日点 ---- */

static int day_of_week(int y, int m, int d)
{
    static const int t[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
    if (m < 3) y--;
    return (y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7;
}

/* ---- 月历装饰层:todo 红框 + 节假日/补班重上色(M3.2 从 render_calendar_overlay
 * 抽出,calendar_overlay 本月页与 month_view 浏览页共用)。month_obj 为含
 * todo_days/holidays/workdays 的 cJSON 对象;today_mday<0 = 浏览月(基座没画
 * "今天"黑底,重上色无需跳过任何日)。 ---- */

static void apply_month_decor(uint8_t *bw, uint8_t *red,
                              int year, int month, int today_mday,
                              const cJSON *month_obj)
{
    g_bw = bw; g_red = red;

    /* 格子几何与数字倍数全部取自月历基座(epd_calendar_metrics)，两处不同步
     * 会留 1x 残影(5.83 实录)。 */
    const epd_cal_metrics_t *cm = epd_calendar_metrics();
    int ns = cm->ns;
    int margin = cm->margin;
    int sq = cm->sq;
    static const int mdays[] = {31,28,31,30,31,30,31,31,30,31,30,31};
    int dim = mdays[month - 1];
    if (month == 2 && (year % 400 == 0 || (year % 4 == 0 && year % 100)))
        dim = 29;
    int fw = day_of_week(year, month, 1);
    int nrows = (fw + dim + 6) / 7;
    int colw = (epd_width() - margin * 2) / 7;
    int rowh = (epd_height() - cm->grid_y - 4) / nrows;

    const cJSON *td = cJSON_GetObjectItem(month_obj, "todo_days");
    if (cJSON_IsArray(td)) {
        const cJSON *it;
        cJSON_ArrayForEach(it, td) {
            if (!cJSON_IsNumber(it)) continue;
            int day = it->valueint;
            if (day < 1 || day > dim) continue;
            int col = (fw + day - 1) % 7, row = (fw + day - 1) / 7;
            int cx = margin + col * colw + colw / 2;
            int cy = cm->grid_y + row * rowh + rowh / 2;
            frame_rect(cx - sq / 2 - 3, cy - sq / 2 - 5,
                       cx + sq / 2 + 3, cy + sq / 2 + 5, CLR_RED, 2);
        }
    }
    /* ---- 日期数字重上色(用户裁决 10-30,替代旧节假日黑框) ----
     * 法定节假日=红字;补班工作日=黑字;今天=黑底白字(基座已画,跳过)。
     * 基座默认:周末列红字、工作日列黑字 → 只重画会变色的组合:
     *   节假日落在工作日列(黑→红)、补班落在周末列(红→黑)。 */
    {
        u8g2_font_t font;
        memset(&font, 0, sizeof(font));
        font.draw_hv_line = u8g2_draw_hv_line;
        u8g2_SetFont(&font, cm->day_font);
        u8g2_SetBackgroundColor(&font, U_WHITE);
        u8g2_SetFontMode(&font, 0);

        const cJSON *hol = cJSON_GetObjectItem(month_obj, "holidays");
        if (cJSON_IsArray(hol)) {
            const cJSON *it;
            cJSON_ArrayForEach(it, hol) {
                cJSON *d = cJSON_GetObjectItem(it, "d");
                if (!cJSON_IsNumber(d)) continue;
                int day = d->valueint;
                if (day < 1 || day > dim) continue;
                int col = (fw + day - 1) % 7;
                if (col == 0 || col == 6) continue;  /* 周末列本就红字 */
                if (today_mday > 0 && day == today_mday)
                    continue;   /* 今天黑底白字优先 */
                int row = (fw + day - 1) / 7;
                int cx = margin + col * colw + colw / 2;
                int cy = cm->grid_y + row * rowh + rowh / 2;
                fill_rect(cx - sq / 2, cy - sq / 2,
                          cx + sq / 2, cy + sq / 2, CLR_WHITE);
                char nb[8];
                snprintf(nb, sizeof(nb), "%u", (unsigned)(uint8_t)day);
                u8g2_SetForegroundColor(&font, U_RED);
                int nw = text_w(&font, nb, ns);
                draw_text(&font, cx - nw / 2, cy + cm->day_dy, nb, ns);
            }
        }
        const cJSON *wd = cJSON_GetObjectItem(month_obj, "workdays");
        if (cJSON_IsArray(wd)) {
            const cJSON *it;
            cJSON_ArrayForEach(it, wd) {
                if (!cJSON_IsNumber(it)) continue;
                int day = it->valueint;
                if (day < 1 || day > dim) continue;
                int col = (fw + day - 1) % 7;
                if (col != 0 && col != 6) continue;  /* 工作日列本就黑字 */
                if (today_mday > 0 && day == today_mday) continue;
                int row = (fw + day - 1) / 7;
                int cx = margin + col * colw + colw / 2;
                int cy = cm->grid_y + row * rowh + rowh / 2;
                fill_rect(cx - sq / 2, cy - sq / 2,
                          cx + sq / 2, cy + sq / 2, CLR_WHITE);
                char nb[8];
                snprintf(nb, sizeof(nb), "%u", (unsigned)(uint8_t)day);
                u8g2_SetForegroundColor(&font, U_BLACK);
                int nw = text_w(&font, nb, ns);
                draw_text(&font, cx - nw / 2, cy + cm->day_dy, nb, ns);
            }
        }
    }
}

static void render_calendar_overlay(uint8_t *bw, uint8_t *red,
                                    const char *payload)
{
    time_t now;
    struct tm tm_now;
    time(&now);
    localtime_r(&now, &tm_now);
    int year = tm_now.tm_year + 1900, month = tm_now.tm_mon + 1;

    epd_calendar_render_month(bw, red, year, month, tm_now.tm_mday);

    cJSON *root = cJSON_Parse(payload);
    cJSON *ov = root ? cJSON_GetObjectItem(root, "overlay") : NULL;
    if (!cJSON_IsObject(ov)) { if (root) cJSON_Delete(root); return; }
    apply_month_decor(bw, red, year, month, tm_now.tm_mday, ov);
    cJSON_Delete(root);
}

/* ---- month_view:任意月浏览页(docs/74 M3.2,语音"看下个月") ----
 * 载荷 {"mode":"month_view","month":{"year":2026,"month":11,
 *   "todo_days":[21,23],"holidays":[{"d":1,"name":"元旦"}],"workdays":[…]}}
 * 键名刻意不用顶层 "overlay" — display_mode stash_overlay_from() 会把
 * 顶层 overlay 收编进当日暂存,下月节假日就会画到本月常驻主页上。 */
/* ---- 复合 dashboard (5.83 专属, 74 §7.2) ----
 * 版式: 左栏 ~430px 紧凑月历(1x 日期) + 竖线 + 右栏 ~218px
 * (天气块上 / 今日待办中 / 药格迷你条下)。
 * 载荷: {"mode":"dash","dash":{calendar:{todo_days,holidays,workdays},
 *   weather:{desc,temp_c,humidity,city}, todos:[{time,text,today}],
 *   med:{days:[{date,slots:[..]}], today_idx}}} */

static void utf8_trunc_to_width(u8g2_font_t *font, char *s, int max_w);
static void utf8_trunc_to_width_r(u8g2_font_t *font, char *s, int max_w,
                                   int num, int den);

static void render_dashboard(uint8_t *bw, uint8_t *red, const char *payload)
{
    memset(bw, 0xFF, epd_buf_size());
    memset(red, 0x00, epd_buf_size());
    g_bw = bw; g_red = red;

    u8g2_font_t font;
    memset(&font, 0, sizeof(font));
    font.draw_hv_line = u8g2_draw_hv_line;
    u8g2_SetBackgroundColor(&font, U_WHITE);
    u8g2_SetFontMode(&font, 1);

    cJSON *root = cJSON_Parse(payload);
    cJSON *dash = root ? cJSON_GetObjectItem(root, "dash") : NULL;
    if (!cJSON_IsObject(dash)) dash = root;

    /* ---- 布局 ---- */
    /* XL(7.5" 880×528, 用户 12-21 逐项裁决): 左栏 540(7 列×76px 容 42px 原生
     * 数字)、右栏 330；月标题/农历 ×2(1x 16px 三色屏发虚)；周标题改黑底红两端
     * 白字 ×2(无底色细字不清)；日数字原生 logisoso42(比 wqy16×2 的 32px 稍大、
     * 无锯齿)。SMALL/LARGE 维持 648×480 原版式。 */
    const bool xl = (epd_tier() == EPD_TIER_XL);
    const int cal_w = xl ? 540 : 430;
    const int right_x = cal_w + 6;
    const int right_w = epd_width() - right_x - 4;

    /* ---- 标题栏(全宽) ---- */
    draw_title_bar(&font, "安伴");

    /* ---- 左栏:紧凑月历 ---- */
    time_t now;
    struct tm tm_now;
    time(&now);
    localtime_r(&now, &tm_now);
    int year = tm_now.tm_year + 1900, month = tm_now.tm_mon + 1;
    int today_mday = tm_now.tm_mday;

    /* 月标题 + 完整农历(月+日) */
    const int ts = xl ? 2 : 1;
    const int mtitle_y = TITLE_H + (xl ? 38 : 16);
    u8g2_SetFont(&font, u8g2_font_wqy16_t_gb2312a);
    u8g2_SetForegroundColor(&font, U_BLACK);
    char mtitle[32];
    snprintf(mtitle, sizeof(mtitle), "%d年%d月", year, month);
    draw_text(&font, 8, mtitle_y, mtitle, ts);

    struct Lunar_Date ld;
    LUNAR_SolarToLunar(&ld, year, month, today_mday);
    char lunar_full[20];
    snprintf(lunar_full, sizeof(lunar_full), "%s%s",
             Lunar_MonthString[ld.Month], Lunar_DateString[ld.Date]);
    u8g2_SetForegroundColor(&font, U_RED);
    draw_text(&font, 8 + text_w(&font, mtitle, ts) + 12, mtitle_y,
              lunar_full, ts);

    /* 星期栏 */
    int wh_y = TITLE_H + (xl ? 46 : 22), wh_h = xl ? 36 : 20;
    int cal_top = wh_y + wh_h + 2;
    int cal_margin = 4;
    int colw = (cal_w - cal_margin * 2) / 7;
    static const char *wd_short[7] = {"日","一","二","三","四","五","六"};
    u8g2_SetFont(&font, u8g2_font_wqy16_t_gb2312a);
    if (xl) {
        fill_rect(0, wh_y, cal_w - 1, wh_y + wh_h - 1, CLR_BLACK);
        fill_rect(0, wh_y, cal_margin + colw - 1, wh_y + wh_h - 1, CLR_RED);
        fill_rect(cal_margin + 6 * colw, wh_y, cal_w - 1, wh_y + wh_h - 1,
                  CLR_RED);
    }
    for (int c = 0; c < 7; c++) {
        if (xl) {
            u8g2_SetForegroundColor(&font, U_WHITE);
            int tw = text_w(&font, wd_short[c], 2);
            int cx = cal_margin + c * colw + colw / 2;
            draw_text(&font, cx - tw / 2, wh_y + 31, wd_short[c], 2);
        } else {
            u8g2_SetForegroundColor(&font,
                (c == 0 || c == 6) ? U_RED : U_BLACK);
            int tw = text_w(&font, wd_short[c], 1);
            int cx = cal_margin + c * colw + colw / 2;
            draw_text(&font, cx - tw / 2, wh_y + 14, wd_short[c], 1);
        }
    }
    if (!xl) fill_rect(0, wh_y + wh_h, cal_w, wh_y + wh_h, CLR_BLACK);

    /* 日格:数字 2x(36px), 今日黑底白字, 待办红框(用户裁决 11-18) */
    static const int mdays[] = {31,28,31,30,31,30,31,31,30,31,30,31};
    int dim = mdays[month - 1];
    if (month == 2 && (year % 400 == 0 || (year % 4 == 0 && year % 100)))
        dim = 29;
    int fw = day_of_week(year, month, 1);
    int nrows = (fw + dim + 6) / 7;
    int cal_bottom = epd_height() - 4;
    int rowh = (cal_bottom - cal_top) / nrows;
    int ns = xl ? 1 : 2;  /* 数字 2x(32px), wqy16 统一透明模式(用户裁决 11-18) */
    int sq = xl ? 50 : 44;  /* 今日高亮块(用户裁决:框再大一些) */
    int day_dy = xl ? 21 : 14;  /* 数字基线相对格心 */

    u8g2_SetFont(&font, xl ? u8g2_font_logisoso42_tn
                           : u8g2_font_wqy16_t_gb2312a);
    u8g2_SetFontMode(&font, 1);
    for (int d = 1; d <= dim; d++) {
        int col = (fw + d - 1) % 7, row = (fw + d - 1) / 7;
        int cx = cal_margin + col * colw + colw / 2;
        int cy = cal_top + row * rowh + rowh / 2;
        char nb[12];
        snprintf(nb, sizeof(nb), "%d", d);
        if (d == today_mday) {
            /* 用户裁决(11-18): 今日=红底白字(非黑底), 框加大 */
            fill_rect(cx - sq / 2, cy - sq / 2, cx + sq / 2, cy + sq / 2,
                      CLR_RED);
            u8g2_SetForegroundColor(&font, U_WHITE);
        } else {
            u8g2_SetForegroundColor(&font,
                (col == 0 || col == 6) ? U_RED : U_BLACK);
        }
        int nw = text_w(&font, nb, ns);
        draw_text(&font, cx - nw / 2, cy + day_dy, nb, ns);
    }
    u8g2_SetForegroundColor(&font, U_BLACK);

    /* overlay 框线(todo_days 红框, 用户裁决:框再大一些) */
    cJSON *cal = cJSON_GetObjectItem(dash, "calendar");
    if (cJSON_IsObject(cal)) {
        cJSON *td = cJSON_GetObjectItem(cal, "todo_days");
        if (cJSON_IsArray(td)) {
            cJSON *it;
            cJSON_ArrayForEach(it, td) {
                if (!cJSON_IsNumber(it)) continue;
                int day = it->valueint;
                if (day < 1 || day > dim) continue;
                int col = (fw + day - 1) % 7, row = (fw + day - 1) / 7;
                int cx = cal_margin + col * colw + colw / 2;
                int cy = cal_top + row * rowh + rowh / 2;
                frame_rect(cx - sq / 2 - 4, cy - sq / 2 - 4,
                           cx + sq / 2 + 4, cy + sq / 2 + 4, CLR_RED, 3);
            }
        }
    }

    /* ---- 竖线分隔 ---- */
    fill_rect(cal_w + 2, TITLE_H + 4, cal_w + 2, epd_height() - 4, CLR_BLACK);

    /* ---- 右栏:天气(无图标,纯文字) ---- */
    int ry = TITLE_H + 12;
    /* 右栏正文：XL 用 Hiragino Sans GB W3 22px 原生点阵(用户 12-21 四轮：16px 太小
     * → ×2 与标题同大 → 3/2 缩放"很难看" → 宋体 22 → 选⑤黑体 22)，行距 36；
     * SMALL/LARGE 维持 wqy16 1x/24。 */
    const int bn = 1, bd = 1;
    const int lh = xl ? 36 : 24, lbase = xl ? 20 : 14;   /* hiragino22 ascent 20 */
    const uint8_t *body_font = xl ? u8g2_font_hiragino22b_t_gb2312a
                                 : u8g2_font_wqy16_t_gb2312a;
    cJSON *wx = cJSON_GetObjectItem(dash, "weather");
    u8g2_SetFont(&font, u8g2_font_wqy16_t_gb2312a);
    if (cJSON_IsObject(wx)) {
        const char *desc = "";
        cJSON *dsc = cJSON_GetObjectItem(wx, "desc");
        cJSON *tc = cJSON_GetObjectItem(wx, "temp_c");
        cJSON *hu = cJSON_GetObjectItem(wx, "humidity");
        if (cJSON_IsString(dsc)) desc = dsc->valuestring;

        /* 温度大字(红色)；缺数据不画——此前 None→"0°" 误显(12-21 实录) */
        if (cJSON_IsNumber(tc)) {
            char tbuf[16];
            snprintf(tbuf, sizeof(tbuf), "%d°", (int)tc->valuedouble);
            u8g2_SetForegroundColor(&font, U_RED);
            draw_text(&font, right_x + 4, ry + 20, tbuf, 2);
        }

        /* 天气描述 */
        u8g2_SetForegroundColor(&font, U_BLACK);
        u8g2_SetFont(&font, body_font);
u8g2_SetFontMode(&font, 1);  /* SetFont 换字体会清透明模式(白字黑底会变实块) */
        draw_text_r(&font, right_x + 70, ry + lbase, desc, bn, bd);

        if (cJSON_IsNumber(hu)) {
            char hbuf[20];
            snprintf(hbuf, sizeof(hbuf), "湿度 %d%%", (int)hu->valuedouble);
            draw_text_r(&font, right_x + 70, ry + (xl ? 46 : 34), hbuf, bn, bd);
        }
    } else {
        u8g2_SetForegroundColor(&font, U_BLACK);
        u8g2_SetFont(&font, body_font);
u8g2_SetFontMode(&font, 1);  /* SetFont 换字体会清透明模式(白字黑底会变实块) */
        draw_text_r(&font, right_x + 4, ry + (xl ? lbase : 8), "天气待开通", bn, bd);
    }
    ry += 56;
    fill_rect(right_x, ry, epd_width() - 4, ry, CLR_BLACK);
    ry += 6;

    /* ---- 右栏:待办(今日 HH:MM + 近期 M/D, 总计 ≤9 行) ---- */
    /* 用户裁决(11-18): 标题行红底白字 2x(32px)+加粗(双重绘制偏移 1px) */
    fill_rect(right_x, ry - 6, epd_width() - 4, ry + 36, CLR_RED);
    u8g2_SetFont(&font, u8g2_font_wqy16_t_gb2312a);
    u8g2_SetFontMode(&font, 1);
    u8g2_SetForegroundColor(&font, U_WHITE);
    draw_text(&font, right_x + 6, ry + 24, "今日待办", 2);
    draw_text(&font, right_x + 7, ry + 24, "今日待办", 2);  /* 伪粗体 */
    u8g2_SetForegroundColor(&font, U_BLACK);
    ry += 42;

    u8g2_SetFont(&font, body_font);
u8g2_SetFontMode(&font, 1);  /* SetFont 换字体会清透明模式(白字黑底会变实块) */
    cJSON *todos = cJSON_GetObjectItem(dash, "todos");
    int line_count = 0;
    /* XL：24px 行距 36 下 8 行刚好到底（9 行溢出 ~14px）→ 总 8、今日 ≤5，
     * 近期补满（今日 4→近期 4，今日 5→近期 3）；SMALL/LARGE 维持 9/6。 */
    int max_lines = xl ? 8 : 9;
    if (cJSON_IsArray(todos)) {
        cJSON *it;
        /* 今日:time+text, 最多 6 行(XL 5) */
        cJSON_ArrayForEach(it, todos) {
            if (line_count >= (xl ? 5 : 6) || line_count >= max_lines) break;
            cJSON *tdy = cJSON_GetObjectItem(it, "today");
            if (!cJSON_IsTrue(tdy)) continue;
            cJSON *tm = cJSON_GetObjectItem(it, "time");
            cJSON *tx = cJSON_GetObjectItem(it, "text");
            if (!cJSON_IsString(tx)) continue;
            /* 用户裁决(11-18): 时间+正文统一 wqy16 1x(16px)——24px 不好看 */
            const char *tms = cJSON_IsString(tm) ? tm->valuestring : "";
            char line[48];
            snprintf(line, sizeof(line), "%s %s", tms,
                     tx->valuestring);
            utf8_trunc_to_width_r(&font, line, right_w - 8, bn, bd);
            draw_text_r(&font, right_x + 4, ry + lbase, line, bn, bd);
            ry += lh;
            line_count++;
        }
    }
    if (line_count == 0) {
        /* XL: 24px——1x 16px"比较小、比较浅"、×2 又与标题同大(用户 12-21 两轮) */
        draw_text_r(&font, right_x + 4, ry + lbase, "今天没有安排", bn, bd);
        ry += lh;
    }
    /* 分隔 —— XL 两块之间留 16px(用户 12-21:先要空行, 字体放大后 28px 又太大) */
    ry += 4 + (xl ? 12 : 0);

    /* 近期:date+text, 补满到 9 行 */
    cJSON *upc = cJSON_GetObjectItem(dash, "upcoming");
    if (cJSON_IsArray(upc) && line_count < max_lines) {
        fill_rect(right_x, ry - 6, epd_width() - 4, ry + 36, CLR_RED);
        u8g2_SetFont(&font, u8g2_font_wqy16_t_gb2312a);
        u8g2_SetFontMode(&font, 1);
        u8g2_SetForegroundColor(&font, U_WHITE);
        draw_text(&font, right_x + 6, ry + 24, "近期待办", 2);
        draw_text(&font, right_x + 7, ry + 24, "近期待办", 2);  /* 伪粗体 */
        u8g2_SetForegroundColor(&font, U_BLACK);
        ry += 42;
        u8g2_SetFont(&font, body_font);
u8g2_SetFontMode(&font, 1);  /* SetFont 换字体会清透明模式(白字黑底会变实块) */
        cJSON *it;
        cJSON_ArrayForEach(it, upc) {
            if (line_count >= max_lines) break;
            cJSON *dt = cJSON_GetObjectItem(it, "date");
            cJSON *tx = cJSON_GetObjectItem(it, "text");
            if (!cJSON_IsString(tx)) continue;
            /* 用户裁决(11-18): 日期+正文统一 wqy16 1x(16px) */
            const char *dts = cJSON_IsString(dt) ? dt->valuestring : "";
            char line[48];
            snprintf(line, sizeof(line), "%s %s", dts,
                     tx->valuestring);
            utf8_trunc_to_width_r(&font, line, right_w - 8, bn, bd);
            draw_text_r(&font, right_x + 4, ry + lbase, line, bn, bd);
            ry += lh;
            line_count++;
        }
    }

    if (root) cJSON_Delete(root);
}

static void utf8_trunc_to_width(u8g2_font_t *font, char *s, int max_w);
static void utf8_trunc_to_width_r(u8g2_font_t *font, char *s, int max_w,
                                   int num, int den);

static void render_month_view(uint8_t *bw, uint8_t *red, const char *payload)
{
    cJSON *root = cJSON_Parse(payload);
    cJSON *mv = root ? cJSON_GetObjectItem(root, "month") : NULL;
    cJSON *y = cJSON_IsObject(mv) ? cJSON_GetObjectItem(mv, "year") : NULL;
    cJSON *m = cJSON_IsObject(mv) ? cJSON_GetObjectItem(mv, "month") : NULL;
    if (!cJSON_IsNumber(y) || !cJSON_IsNumber(m) ||
        y->valueint < 2000 || y->valueint > 2099 ||
        m->valueint < 1 || m->valueint > 12) {
        epd_calendar_render(bw, red);   /* 载荷残缺 → 本月兜底 */
        if (root) cJSON_Delete(root);
        return;
    }
    epd_calendar_render_month(bw, red, y->valueint, m->valueint, -1);
    apply_month_decor(bw, red, y->valueint, m->valueint, -1, mv);
    if (root) cJSON_Delete(root);
}

/* ---- todo 表格页(用户裁决 10-30:日期|时间|事项 三列,今天红/未来黑) ---- */

static void utf8_trunc_to_width_r(u8g2_font_t *font, char *s, int max_w,
                                   int num, int den)
{
    while (*s && text_w_r(font, s, num, den) > max_w) {
        int len = (int)strlen(s);
        while (len > 0 && (s[len - 1] & 0xC0) == 0x80) len--;
        if (len > 0) len--;
        if (len <= 0) { s[0] = '\0'; break; }
        s[len] = '\0';
    }
}

static void utf8_trunc_to_width(u8g2_font_t *font, char *s, int max_w)
{
    utf8_trunc_to_width_r(font, s, max_w, 1, 1);
}

static void render_todo_table(uint8_t *bw, uint8_t *red, const char *payload)
{
    memset(bw, 0xFF, epd_buf_size());
    memset(red, 0x00, epd_buf_size());
    g_bw = bw; g_red = red;

    static struct { char date[16]; char time[12]; char text[80]; int today; }
        rows[12];
    int n = 0;
    char title[48] = "待办";

    cJSON *root = cJSON_Parse(payload);
    if (root) {
        cJSON *obj = cJSON_GetObjectItem(root, "todo");
        cJSON *t = obj ? cJSON_GetObjectItem(obj, "title") : NULL;
        if (cJSON_IsString(t)) snprintf(title, sizeof(title), "%s", t->valuestring);
        cJSON *arr = cJSON_GetObjectItem(obj ? obj : root, "items");
        cJSON *it;
        cJSON_ArrayForEach(it, arr) {
            if (n >= 12) break;
            rows[n].date[0] = rows[n].time[0] = rows[n].text[0] = '\0';
            rows[n].today = 0;
            cJSON *d = cJSON_GetObjectItem(it, "date");
            if (cJSON_IsString(d)) {                  /* v2 行 {date,time,text,today} */
                snprintf(rows[n].date, sizeof(rows[n].date), "%s", d->valuestring);
                cJSON *tm = cJSON_GetObjectItem(it, "time");
                cJSON *tx = cJSON_GetObjectItem(it, "text");
                cJSON *td = cJSON_GetObjectItem(it, "today");
                if (cJSON_IsString(tm))
                    snprintf(rows[n].time, sizeof(rows[n].time), "%s", tm->valuestring);
                if (cJSON_IsString(tx))
                    snprintf(rows[n].text, sizeof(rows[n].text), "%s", tx->valuestring);
                rows[n].today = cJSON_IsTrue(td);
                n++;
            } else if (cJSON_IsObject(it)) {          /* 旧行 {time,text,done} */
                cJSON *tm = cJSON_GetObjectItem(it, "time");
                cJSON *tx = cJSON_GetObjectItem(it, "text");
                cJSON *dn = cJSON_GetObjectItem(it, "done");
                if (cJSON_IsString(tm))
                    snprintf(rows[n].time, sizeof(rows[n].time), "%s", tm->valuestring);
                if (cJSON_IsString(tx))
                    snprintf(rows[n].text, sizeof(rows[n].text), "%s%s",
                             tx->valuestring, cJSON_IsTrue(dn) ? " [已毕]" : "");
                n++;
            } else if (cJSON_IsString(it)) {          /* 裸字符串 */
                snprintf(rows[n].text, sizeof(rows[n].text), "%s", it->valuestring);
                n++;
            }
        }
        cJSON_Delete(root);
    }
    if (n == 0) { snprintf(rows[0].text, sizeof(rows[0].text), "今天没有安排"); n = 1; }

    u8g2_font_t font;
    memset(&font, 0, sizeof(font));
    font.draw_hv_line = u8g2_draw_hv_line;
    u8g2_SetFont(&font, u8g2_font_wqy16_t_gb2312a);
    u8g2_SetFontMode(&font, 1);
    u8g2_SetBackgroundColor(&font, U_WHITE);

    draw_title_bar(&font, title);

    /* 5.83 用户裁决(11-18): 保持 1x 字号——大屏价值=多行(12 满编 vs 4.2 的
     * 7-8 行)+事项列吃满余宽,不做字号放大。列宽 648 专属(c1=100/c2=190)。
     * XL(7.5" 880×528, 用户 12-21): 正文 Hiragino W6 22px、行距 36、表头 36、
     * 列宽 c1=140/c2=280——1x 在此只剩页面上半块。 */
    const bool xl = (epd_tier() == EPD_TIER_XL);
    const int top = TITLE_H + 4, hdr_h = xl ? 36 : 26;
    const int c1 = xl ? 140 : (epd_width() >= 600 ? 100 : 64);
    const int c2 = xl ? 280 : (epd_width() >= 600 ? 190 : 122);
    const int row_min = xl ? 36 : 26;
    const int x_end = epd_width() - 1;
    int avail = epd_height() - 3 - (top + hdr_h);
    int max_rows = avail / row_min;
    if (max_rows > 12) max_rows = 12;
    if (n > max_rows) n = max_rows;
    int row_h = avail / n;
    if (row_h > (xl ? 72 : 44)) row_h = xl ? 72 : 44;
    const int bot = top + hdr_h + n * row_h - 1;

    /* 表头黑底反白 + 列线 + 行线 */
    fill_rect(1, top, x_end, top + hdr_h - 1, CLR_BLACK);
    fill_rect(c1, top, c1 + 1, bot, CLR_BLACK);
    fill_rect(c2, top, c2 + 1, bot, CLR_BLACK);
    frame_rect(1, top, x_end, bot, CLR_BLACK, 2);
    for (int i = 1; i < n; i++)
        fill_rect(2, top + hdr_h + i * row_h - 1, x_end - 1,
                  top + hdr_h + i * row_h - 1, CLR_BLACK);

    if (xl) u8g2_SetFont(&font, u8g2_font_hiragino22b_t_gb2312a);
u8g2_SetFontMode(&font, 1);  /* SetFont 换字体会清透明模式(白字黑底会变实块) */
    const int tbase = xl ? 27 : 19;   /* 文字基线相对行顶 */
    u8g2_SetForegroundColor(&font, U_WHITE);
    draw_text(&font, 10, top + tbase, "日期", 1);
    draw_text(&font, c1 + 8, top + tbase, "时间", 1);
    draw_text(&font, c2 + 8, top + tbase, "事项", 1);

    for (int i = 0; i < n; i++) {
        int ry = top + hdr_h + i * row_h + (row_h + (xl ? 22 : 16)) / 2;
        /* 用户裁决 10-30: 今天的代办整行红(日期+时间+事项),未来行黑 */
        u8g2_SetForegroundColor(&font, rows[i].today ? U_RED : U_BLACK);
        draw_text(&font, 8, ry, rows[i].date, 1);
        draw_text(&font, c1 + 6, ry, rows[i].time, 1);
        utf8_trunc_to_width(&font, rows[i].text, x_end - (c2 + 8) - 6);
        draw_text(&font, c2 + 8, ry, rows[i].text, 1);
    }
}

/* ---- 分发 ---- */

void epd_pages_render(int mode, const char *payload_json,
                      uint8_t *bw, uint8_t *red)
{
    const char *payload = (payload_json && payload_json[0]) ? payload_json : "{}";
    switch (mode) {
    case DMODE_CALENDAR:
        epd_calendar_render(bw, red);
        break;
    case DMODE_CALENDAR_OVERLAY:
        render_calendar_overlay(bw, red, payload);
        break;
    case DMODE_WEATHER:
        render_lines_from_json(bw, red, payload, "weather", NULL, 0);
        break;
    case DMODE_MSG:
        render_lines_from_json(bw, red, payload, "msg", NULL, 0);
        break;
    case DMODE_TODO:
        if (epd_width() >= 400)   /* 4.2吋(400×300)横置:按宽判,HEIGHT=300 会误走旧分支(10-30 实录) */
            render_todo_table(bw, red, payload);
        else
            render_lines_from_json(bw, red, payload, "todo", "items", -1);
        break;
    case DMODE_STATUS:
        render_status(bw, red);
        break;
    case DMODE_MEDGRID:
        render_medgrid(bw, red, payload);
        break;
    case DMODE_MONTH_VIEW:
        render_month_view(bw, red, payload);
        break;
    case DMODE_DASH:
        render_dashboard(bw, red, payload);
        break;
    default:
        epd_calendar_render(bw, red);
        break;
    }
}
