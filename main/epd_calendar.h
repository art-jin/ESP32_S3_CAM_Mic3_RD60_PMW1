#ifndef EPD_CALENDAR_H
#define EPD_CALENDAR_H

#include <stdbool.h>
#include <stdint.h>

/* Lunar calendar renderer ported from ArtInk58 (bench-verified on this
 * very panel). Renders the current month into the caller's EPD planes. */

/* 月历版式常量（按 epd_tier() 分档）。epd_pages.c apply_month_decor 在
 * 基座之上重画"今天/待办/节假日"，格子几何与数字倍数必须与基座逐像素
 * 一致——以前靠两处手工同步(5.83 实录:不同步留 1x 残影)，现统一从这里取。 */
typedef struct {
    int margin;    /* 网格左右留白 */
    int header_y;  /* 日期表头基线 */
    int wh_y;      /* 周标题条顶 */
    int wh_h;      /* 周标题条高 */
    int grid_y;    /* 日期网格顶 */
    int ns;        /* 日期数字放大倍数(1=原生) */
    int sq;        /* "今天"黑底块边长 */
    const uint8_t *day_font;  /* 日期数字字库 */
    int day_dy;    /* 数字基线相对格心的偏移 */
} epd_cal_metrics_t;

const epd_cal_metrics_t *epd_calendar_metrics(void);

/* True once wall-clock time looks valid (NTP-synced). */
bool epd_calendar_time_ready(void);

/* Render the current month (header + lunar info + weekday bar + day grid,
 * today highlighted in red). Falls back to the compile date when time is
 * not yet valid. */
void epd_calendar_render(uint8_t *bw, uint8_t *red);

/* Render an arbitrary month (docs/74 M3.2 month_view). today_day < 0 =
 * browse view: no today highlight, header lunar info taken from the 1st
 * of that month (用户裁决 10-31:浏览月没有"今天"概念). */
void epd_calendar_render_month(uint8_t *bw, uint8_t *red,
                               int year, int month, int today_day);

#endif
