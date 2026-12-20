/* epd_calendar.c — lunar-calendar page, ported verbatim from ArtInk58's
 * main.c rendering pipeline (u8g2 glyph bridge + calendar layout). The
 * neck keeps this on the e-ink between daily re-renders. */
#include "epd_calendar.h"
#include "epd.h"
#include "fonts.h"
#include "lunar.h"
#include "u8g2_font.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>

#define CLR_BLACK 0
#define CLR_RED   1
#define CLR_WHITE 2

#define U_BLACK  0x0000
#define U_RED    0xF800
#define U_WHITE  0xFFFF

/* ---- Pixel operations ---- */

static uint8_t *g_bw, *g_red;

/* 放大绘制(74 §7.4 P2, 5.83 吋):与 epd_pages.c v3 同款机制 — 缩放只作用于
 * 字形像素,原点 (g_ox,g_oy) 不缩放。仅日期数字用 2x(36px,老爹可读性),
 * 表头/农历行维持 1x。 */
static int g_scale = 1;
static int g_ox = 0, g_oy = 0;

static void set_pixel(uint8_t *bw, uint8_t *red, int x, int y, int color)
{
    if (x < 0 || x >= epd_width() || y < 0 || y >= epd_height()) return;
    int idx = y * (epd_width() / 8) + x / 8;
    int bit = 7 - (x % 8);
    switch (color) {
        case CLR_BLACK: bw[idx] &= ~(1 << bit); red[idx] &= ~(1 << bit); break;
        case CLR_RED:   bw[idx] &= ~(1 << bit); red[idx] |=  (1 << bit); break;
        case CLR_WHITE: bw[idx] |=  (1 << bit); red[idx] &= ~(1 << bit); break;
    }
}

static void fill_rect(uint8_t *bw, uint8_t *red,
                      int x0, int y0, int x1, int y1, int color)
{
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++)
            set_pixel(bw, red, x, y, color);
}

/* ---- u8g2 integration ---- */

static void u8g2_draw_hv_line(u8g2_font_t *u, int16_t x, int16_t y,
                               int16_t len, uint8_t dir, uint16_t color)
{
    int c = (color == U_RED) ? CLR_RED : (color == U_WHITE) ? CLR_WHITE : CLR_BLACK;
    for (int i = 0; i < len; i++)
        for (int dy = 0; dy < g_scale; dy++)
            for (int dx = 0; dx < g_scale; dx++) {
                int px = g_ox + (int)(dir == 0 ? x + i : x) * g_scale + dx;
                int py = g_oy + (int)(dir == 0 ? y : y + i) * g_scale + dy;
                set_pixel(g_bw, g_red, px, py, c);
            }
}

static uint16_t utf8_next(const char **s)
{
    const uint8_t *p = (const uint8_t *)*s;
    uint16_t cp;
    if (p[0] < 0x80) {
        cp = p[0];
        *s += 1;
    } else if ((p[0] & 0xE0) == 0xC0) {
        cp = (p[0] & 0x1F) << 6 | (p[1] & 0x3F);
        *s += 2;
    } else {
        cp = (p[0] & 0x0F) << 12 | (p[1] & 0x3F) << 6 | (p[2] & 0x3F);
        *s += 3;
    }
    return cp;
}

static int16_t draw_utf8(u8g2_font_t *font, int16_t x, int16_t y, const char *s)
{
    /* 2026-11-05 修复:本路径给 DrawGlyph 传绝对坐标,但 P2 的 g_ox/g_oy
     * 锚点会在 u8g2_draw_hv_line 里被二次叠加——上一帧 draw_utf8_scaled
     * (日期数字)留下的锚点(页底"30"处)把次帧 draw_date_header /
     * draw_week_header 的文字整体推到页底("年月农历显示在 30 下一行"
     * 实录);开机首帧锚点为零才显得正常。绝对坐标路径必须清零锚点。 */
    g_ox = 0; g_oy = 0; g_scale = 1;
    while (*s) {
        uint16_t cp = utf8_next(&s);
        int16_t dx = u8g2_DrawGlyph(font, x, y, cp);
        x += dx;
    }
    return x;
}

/* 字形空间局部坐标 → 经 g_scale 放大画到 (x,y)(同 epd_pages draw_text)。 */
static int16_t draw_utf8_scaled(u8g2_font_t *font, int x, int y,
                                const char *s, int scale)
{
    g_ox = x; g_oy = y; g_scale = scale;
    int16_t fx = 0, fy = 0;
    while (*s) {
        uint16_t cp = utf8_next(&s);
        fx += u8g2_DrawGlyph(font, fx, fy, cp);
    }
    g_scale = 1;
    g_ox = 0; g_oy = 0;   /* 锚点即用即清,绝对坐标路径(draw_utf8)不再踩残留 */
    return x + fx * scale;
}

static int16_t get_utf8_width(u8g2_font_t *font, const char *s)
{
    int16_t w = 0;
    while (*s) {
        uint16_t cp = utf8_next(&s);
        w += u8g2_GetGlyphWidth(font, cp);
    }
    return w;
}

/* ---- Date helpers ---- */

static int month_from_str(const char *s)
{
    static const char *m[] = {
        "Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec"
    };
    for (int i = 0; i < 12; i++)
        if (s[0]==m[i][0] && s[1]==m[i][1] && s[2]==m[i][2]) return i + 1;
    return 1;
}

static int day_of_week(int y, int m, int d)
{
    static const int t[] = {0,3,2,5,0,3,5,1,4,6,2,4};
    if (m < 3) y--;
    return (y + y/4 - y/100 + y/400 + t[m-1] + d) % 7;
}

static int days_in_month(int y, int m)
{
    static const int d[] = {31,28,31,30,31,30,31,31,30,31,30,31};
    int n = d[m-1];
    if (m==2 && (y%400==0 || (y%4==0 && y%100!=0))) n = 29;
    return n;
}

/* ---- Calendar rendering (ArtInk58 layout) ---- */

/* 版式档常量（2026-12-20，7.5" 首亮后按用户裁决重排）。SMALL/LARGE 与原
 * `epd_height()>=400` 分支逐项相同（anan 5.83 不变）。XL = 880×528，
 * 0.1855 mm/px：单行表头，年月数字 helvB18×2、中文全部 wqy16(≈2.8mm，原
 * 9px 农历≈1.5mm 老人不可读)；周标题 wqy16×2；日期数字用原生 logisoso54
 * (54px≈10mm，不放大——helvB18 ×3 的 1-bit 台阶用户实录"锯齿")；今日块 68
 * ——6 行月格高 72 刚好容下。 */
static const epd_cal_metrics_t k_m_small = { 6, 28, 32, 22, 54, 1, 30, u8g2_font_helvB18_tn,  6 };
static const epd_cal_metrics_t k_m_large = { 6, 38, 44, 30, 74, 2, 52, u8g2_font_helvB18_tn, 12 };
static const epd_cal_metrics_t k_m_xl    = { 6, 41, 52, 40, 96, 1, 68, u8g2_font_logisoso54_tn, 27 };

const epd_cal_metrics_t *epd_calendar_metrics(void)
{
    switch (epd_tier()) {
        case EPD_TIER_XL:    return &k_m_xl;
        case EPD_TIER_LARGE: return &k_m_large;
        default:             return &k_m_small;
    }
}

static void draw_date_header(u8g2_font_t *font, int year, int month,
                              int y, const struct Lunar_Date *lunar_today)
{
    int x = 6;
    char buf[24];

    u8g2_SetBackgroundColor(font, U_WHITE);
    u8g2_SetFontMode(font, 1);
    u8g2_SetForegroundColor(font, U_BLACK);

    if (epd_tier() == EPD_TIER_XL) {
        /* 单行：2026年12月  冬月廿一  丙午年[马]。中文全部 wqy16 ×2(32px，2px
         * 笔画)：1x 的 1px 笔画在三色屏上发虚(用户 12-20 实录"不清晰")，周标题
         * ×2 清晰可证。总宽≈680px，880 放得下。 */
        snprintf(buf, sizeof(buf), "%d", year);
        u8g2_SetFont(font, u8g2_font_helvB18_tn);
        x = draw_utf8_scaled(font, x, y, buf, 2);
        u8g2_SetFont(font, u8g2_font_wqy16_t_gb2312a);
        x = draw_utf8_scaled(font, x + 6, y, "年", 2);
        snprintf(buf, sizeof(buf), "%d", month);
        u8g2_SetFont(font, u8g2_font_helvB18_tn);
        x = draw_utf8_scaled(font, x + 8, y, buf, 2);
        u8g2_SetFont(font, u8g2_font_wqy16_t_gb2312a);
        x = draw_utf8_scaled(font, x + 6, y, "月", 2);

        int tx = x + 48;
        if (lunar_today->IsLeap) tx = draw_utf8_scaled(font, tx, y, Lunar_MonthLeapString[1], 2);
        snprintf(buf, sizeof(buf), "%s%s",
                 Lunar_MonthString[lunar_today->Month],
                 Lunar_DateString[lunar_today->Date]);
        tx = draw_utf8_scaled(font, tx, y, buf, 2);
        snprintf(buf, sizeof(buf), "%s%s年[%s]",
                 Lunar_StemStrig[LUNAR_GetStem(lunar_today)],
                 Lunar_BranchStrig[LUNAR_GetBranch(lunar_today)],
                 Lunar_ZodiacString[LUNAR_GetZodiac(lunar_today)]);
        draw_utf8_scaled(font, tx + 48, y, buf, 2);
        return;
    }

    snprintf(buf, sizeof(buf), "%d", year);
    u8g2_SetFont(font, u8g2_font_helvB18_tn);
    x = draw_utf8(font, x, y, buf);
    u8g2_SetFont(font, u8g2_font_wqy12_t_lunar);
    x = draw_utf8(font, x, y, "年");

    snprintf(buf, sizeof(buf), "%d", month);
    u8g2_SetFont(font, u8g2_font_helvB18_tn);
    x = draw_utf8(font, x, y, buf);
    u8g2_SetFont(font, u8g2_font_wqy12_t_lunar);
    x = draw_utf8(font, x, y, "月");

    int tx = x + 6;
    u8g2_SetFont(font, u8g2_font_wqy9_t_lunar);
    if (lunar_today->IsLeap) tx = draw_utf8(font, tx, y, Lunar_MonthLeapString[1]);
    snprintf(buf, sizeof(buf), "%s%s",
             Lunar_MonthString[lunar_today->Month],
             Lunar_DateString[lunar_today->Date]);
    draw_utf8(font, tx, y, buf);

    int y2 = y - 13;
    snprintf(buf, sizeof(buf), "%s%s年[%s]",
             Lunar_StemStrig[LUNAR_GetStem(lunar_today)],
             Lunar_BranchStrig[LUNAR_GetBranch(lunar_today)],
             Lunar_ZodiacString[LUNAR_GetZodiac(lunar_today)]);
    draw_utf8(font, tx, y2, buf);
}

static void draw_week_header(u8g2_font_t *font, int x0, int y, int cell_w)
{
    const epd_cal_metrics_t *m = epd_calendar_metrics();
    int h = m->wh_h;
    int x1 = x0 + 7 * cell_w - 1;

    fill_rect(g_bw, g_red, x0, y, x1, y + h - 1, CLR_BLACK);
    fill_rect(g_bw, g_red, x0, y, x0 + cell_w - 1, y + h - 1, CLR_RED);
    fill_rect(g_bw, g_red, x0 + 6 * cell_w, y, x1, y + h - 1, CLR_RED);

    /* XL: wqy16 ×2(32px，用户裁决 12-20：更粗、远可读)；基线按 32px 字身居中 */
    int ws = (epd_tier() == EPD_TIER_XL) ? 2 : 1;
    u8g2_SetFont(font, ws == 2 ? u8g2_font_wqy16_t_gb2312a
                    : (epd_tier() == EPD_TIER_LARGE ? u8g2_font_wqy12_t_lunar
                                                     : u8g2_font_wqy9_t_lunar));
    u8g2_SetFontMode(font, 0);

    for (int d = 0; d < 7; d++) {
        u8g2_SetForegroundColor(font, U_WHITE);
        u8g2_SetBackgroundColor(font, (d == 0 || d == 6) ? U_RED : U_BLACK);

        int cw = get_utf8_width(font, Lunar_DayString[d]) * ws;
        int cx = x0 + d * cell_w + (cell_w - cw) / 2;
        int cy = y + (ws == 2 ? (h + 20) / 2 : (h + 9) / 2);   /* ×2 字身实测偏下 4px，上移 */
        if (ws == 2) draw_utf8_scaled(font, cx, cy, Lunar_DayString[d], 2);
        else         draw_utf8(font, cx, cy, Lunar_DayString[d]);
    }
}

static void draw_month_days(u8g2_font_t *font, int x0, int y,
                             int today, int fw, int dim, int nrows)
{
    const epd_cal_metrics_t *m = epd_calendar_metrics();
    int ns = m->ns;
    int bw = (epd_width() - x0 * 2) / 7;
    int bh = (epd_height() - y - 4) / nrows;
    int sq = m->sq;

    u8g2_SetBackgroundColor(font, U_WHITE);
    u8g2_SetFontMode(font, 0);

    for (int day = 1; day <= dim; day++) {
        int col = (fw + day - 1) % 7;
        int row = (fw + day - 1) / 7;

        int cx = x0 + col * bw + bw / 2;
        int cy = y + row * bh + bh / 2;

        bool weekend = (col == 0 || col == 6);
        bool is_today = (day == today);

        char num_buf[8];
        snprintf(num_buf, sizeof(num_buf), "%u", (unsigned)(uint8_t)day);

        if (is_today) {
            /* 用户裁决 10-30:当前日期=黑底白字(原红底);今日有代办时
             * overlay 层在其外围再画红框 */
            fill_rect(g_bw, g_red, cx - sq/2, cy - sq/2 - 2, cx + sq/2, cy + sq/2 + 2, CLR_BLACK);
            u8g2_SetFont(font, m->day_font);
            u8g2_SetFontMode(font, 1);
            u8g2_SetForegroundColor(font, U_WHITE);
            int nw = get_utf8_width(font, num_buf) * ns;
            draw_utf8_scaled(font, cx - nw / 2, cy + m->day_dy, num_buf, ns);
            u8g2_SetFontMode(font, 0);
        } else {
            u8g2_SetFont(font, m->day_font);
            u8g2_SetForegroundColor(font, weekend ? U_RED : U_BLACK);
            int nw = get_utf8_width(font, num_buf) * ns;
            draw_utf8_scaled(font, cx - nw / 2, cy + m->day_dy, num_buf, ns);
        }
    }
}

/* ---- Public API ---- */

static void ensure_tz(void)
{
    static bool tz_done;
    if (!tz_done) {
        setenv("TZ", "CST-8", 1);   /* China, no DST */
        tzset();
        tz_done = true;
    }
}

bool epd_calendar_time_ready(void)
{
    time_t now;
    time(&now);
    return now > 1700000000;   /* after 2023-11: NTP-synced */
}

void epd_calendar_render_month(uint8_t *bw, uint8_t *red,
                               int year, int month, int today_day)
{
    ensure_tz();

    if (month < 1) { month += 12; year--; }
    if (month > 12) { month -= 12; year++; }

    int fw    = day_of_week(year, month, 1);
    int dim   = days_in_month(year, month);
    int nrows = (fw + dim + 6) / 7;

    memset(bw, 0xFF, epd_buf_size());
    memset(red, 0x00, epd_buf_size());
    g_bw = bw;
    g_red = red;

    u8g2_font_t font;
    memset(&font, 0, sizeof(font));
    font.draw_hv_line = u8g2_draw_hv_line;

    /* 表头农历参照日:本月=今天;浏览月=该月 1 日(用户裁决 10-31) */
    struct Lunar_Date lunar_ref;
    int lunar_day = (today_day > 0) ? today_day : 1;
    LUNAR_SolarToLunar(&lunar_ref, year, month, lunar_day);

    const epd_cal_metrics_t *m = epd_calendar_metrics();
    int margin = m->margin;
    int cell_w = (epd_width() - margin * 2) / 7;

    draw_date_header(&font, year, month, m->header_y, &lunar_ref);
    draw_week_header(&font, margin, m->wh_y, cell_w);
    draw_month_days(&font, margin, m->grid_y, today_day, fw, dim, nrows);
}

void epd_calendar_render(uint8_t *bw, uint8_t *red)
{
    ensure_tz();
    int year, month, today;
    if (epd_calendar_time_ready()) {
        time_t now;
        struct tm tm_now;
        time(&now);
        localtime_r(&now, &tm_now);
        year  = tm_now.tm_year + 1900;
        month = tm_now.tm_mon + 1;
        today = tm_now.tm_mday;
    } else {
        char mstr[4] = {0};
        int mday;
        sscanf(__DATE__, "%3s %d %d", mstr, &mday, &year);
        month = month_from_str(mstr);
        today = mday;
    }
    epd_calendar_render_month(bw, red, year, month, today);
}
