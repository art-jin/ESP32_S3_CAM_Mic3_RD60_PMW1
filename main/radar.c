/* MS60-1211S80M radar driver — Phase 1.
 *
 * Link: UART1 115200 8N1, ESP TX/RX pins from board_config.h
 * (RAD_TX_GPIO/RAD_RX_GPIO). The AT6010 protocol doc claims a 921600
 * default; this module's firmware actually ships 115200 (measured,
 * tasks/radar-protocol-notes.md).
 *
 * Data path: poll 3.2.6 (cmd 0x30) at 20 Hz. Every reply carries the full
 * fmcw_det_info_t. No-target signature: det_result=0, range=0, conf=0
 * (is_detected stays 1 — it means "frame valid", not "target present").
 *
 * Sensing is switched on at every boot (58 D1 01 01 2B 01) instead of being
 * saved to the radar's flash once: same end state, zero flash wear.
 *
 * Offline detection: 3 consecutive poll cycles (~600 ms) without any valid
 * 0x59 reply -> offline. Radar is then ignored until replies resume.
 */

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"

#include "radar.h"
#include "board_config.h"
#include "events.h"
#include "mode_manager.h"
#include "zone_tracker.h"
#include "radar_turn.h"
#include "mqtt_publisher.h"

#define RAD_UART_NUM    UART_NUM_1
#define RAD_BAUD        115200
/* RAD_TX/RX_GPIO come from board_config.h (differs per board) */
#define RAD_RX_BUF      4096
#define RAD_ACC_MAX     256

#define RAD_POLL_MS     50       /* 20 Hz — 模块内部 41Hz 充裕，软件测速窗口增密 */
#define RAD_OFFLINE_MISS 10      /* 500ms at 20Hz (was 3=600ms at 5Hz, now too tight) */
#define RAD_INIT_RETRIES 3

static const char *TAG = "radar";

static const uint8_t VER_REQ[5]  = {0x58, 0xFE, 0x00, 0x56, 0x01};
static const uint8_t SENS_Q[5]   = {0x58, 0xD0, 0x00, 0x28, 0x01};  /* 3.2.2 sensing status */
/* 3.1.11 波特率切换 -> 115200 (u32 LE). The module can revert to its
 * factory-default 921600 baud (observed after config-flash writes +
 * overnight power cycle) — the driver self-heals this at bring-up. */
static const uint8_t BAUD_115200[9] = {0x58, 0x19, 0x04, 0x00, 0xC2, 0x01, 0x00, 0x38, 0x01};
static const uint8_t SENS_ON[6]  = {0x58, 0xD1, 0x01, 0x01, 0x2B, 0x01};
static const uint8_t DET_Q[5]    = {0x58, 0x30, 0x00, 0x88, 0x00};
/* 3.2.16 breath min distance = 80 (cm) — gates the static ~0.6m desk echo
 * that the breath detector keeps reporting as a phantom presence target.
 * 3.2.10 motion min distance = 50 (cm) trims extreme near-field noise.
 * NB: the micro-motion min-distance command (0x37) is marked ineffective
 * in this firmware version, which is why we gate on breath instead. */
static const uint8_t BR_MIN[7]   = {0x58, 0x3A, 0x02, 0x50, 0x00, 0xE4, 0x00};
static const uint8_t MO_MIN[7]   = {0x58, 0x34, 0x02, 0x32, 0x00, 0xC0, 0x00};
/* 3.2.7 algorithm boundaries (factory, read-only) / 3.2.8 user config. */
static const uint8_t Q_BOUND[5]  = {0x58, 0x32, 0x00, 0x8A, 0x00};
static const uint8_t Q_CFG[5]    = {0x58, 0x33, 0x00, 0x8B, 0x00};
/* 3.1.5 save settings + 3.1.9 system reset. Distance config only takes
 * effect after save + reload on this firmware (verified empirically:
 * 0x34 motion-min reads back live, 0x3A breath-min reads back 0 until
 * save+reset). Saving once per boot is negligible flash wear. */
static const uint8_t SAVE[6]     = {0x58, 0x08, 0x01, 0x01, 0x62, 0x00};
static const uint8_t SYSRST[6]   = {0x58, 0x13, 0x01, 0x01, 0x6D, 0x00};

static SemaphoreHandle_t s_lock;
static radar_target_t s_target;         /* guarded by s_lock */
static volatile bool s_online;
static bool s_ver_ok;

/* rx accumulator + counters (task-local, no locking needed) */
static uint8_t s_acc[RAD_ACC_MAX];
static size_t s_len;
static uint32_t c_rx, c_reply, c_30, c_bad_ck, c_stray, c_miss;

static uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static int16_t  rd_s16(const uint8_t *p) { return (int16_t)rd_u16(p); }
static uint32_t rd_u32(const uint8_t *p) { return (uint32_t)(p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24)); }

/* Speech-activity flag: set by fusion (mic_task) on each accepted DOA,
 * consumed by the still-alarm check in the radar task. Talking counts
 * as substantial activity for the care alarm. */
static volatile bool s_sound_activity;

void radar_notify_sound(void)
{
    s_sound_activity = true;
}

/* ---- Configuration request mailbox (US-010) ----
 * REST handlers post a request; the radar task (sole UART owner)
 * executes it inside its poll loop and signals completion. */
typedef enum {
    RAD_REQ_NONE = 0,
    RAD_REQ_GET_CFG,
    RAD_REQ_SET_CFG,
    RAD_REQ_RESET,
} rad_req_type_t;

typedef struct {
    rad_req_type_t type;
    radar_set_req_t set;
    radar_cfg_t cfg;        /* filled by the radar task */
    bool ok;
} rad_req_t;

static rad_req_t s_req;                     /* guarded by s_req_lock */
static SemaphoreHandle_t s_req_lock;
static SemaphoreHandle_t s_req_done;        /* binary, given on completion */
static volatile bool s_req_pending;

static bool service_link(void);             /* fwd decls: defined below */
static void hist_reset(void);

/* Reply capture targets: when set, handle_reply copies matching payloads */
static volatile uint8_t  s_capture_cmd;     /* 0x32 / 0x33 / 0xD0 */
static radar_cfg_t      *s_capture_dst;
static volatile bool     s_got_bounds, s_got_cfg, s_got_sensing;

static bool req_post(rad_req_type_t type, const radar_set_req_t *set,
                     radar_cfg_t *out, uint32_t timeout_ms)
{
    if (!s_req_lock) return false;
    if (xSemaphoreTake(s_req_lock, pdMS_TO_TICKS(200)) != pdTRUE) return false;
    if (s_req_pending) { xSemaphoreGive(s_req_lock); return false; }  /* busy */
    s_req.type = type;
    s_req.ok = false;
    if (set) s_req.set = *set;
    memset(&s_req.cfg, 0, sizeof(s_req.cfg));
    s_req_pending = true;
    xSemaphoreGive(s_req_lock);

    xSemaphoreTake(s_req_done, 0);          /* clear stale */
    /* Wake the radar task promptly: it polls every <=20 ms anyway. */
    if (xSemaphoreTake(s_req_done, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        /* timeout — reclaim the slot so future requests can proceed */
        xSemaphoreTake(s_req_lock, portMAX_DELAY);
        s_req_pending = false;
        xSemaphoreGive(s_req_lock);
        return false;
    }
    xSemaphoreTake(s_req_lock, portMAX_DELAY);
    bool ok = s_req.ok;
    if (out) *out = s_req.cfg;
    s_req_pending = false;
    xSemaphoreGive(s_req_lock);
    return ok;
}

bool radar_req_get_cfg(radar_cfg_t *out, uint32_t timeout_ms)
{
    return req_post(RAD_REQ_GET_CFG, NULL, out, timeout_ms);
}

bool radar_req_set_cfg(const radar_set_req_t *req, radar_cfg_t *out,
                       uint32_t timeout_ms)
{
    return req_post(RAD_REQ_SET_CFG, req, out, timeout_ms);
}

bool radar_req_reset(uint32_t timeout_ms)
{
    return req_post(RAD_REQ_RESET, NULL, NULL, timeout_ms);
}

/* Build a host command frame: 58 CMD PLEN params... CK16(LE). */
static size_t mk_cmd(uint8_t *buf, uint8_t cmd, const uint8_t *p, uint8_t plen)
{
    buf[0] = 0x58; buf[1] = cmd; buf[2] = plen;
    if (plen) memcpy(buf + 3, p, plen);
    uint16_t sum = 0;
    for (size_t i = 0; i < 3u + plen; i++) sum += buf[i];
    buf[3 + plen] = (uint8_t)(sum & 0xFF);
    buf[4 + plen] = (uint8_t)(sum >> 8);
    return 5u + plen;
}

static void send_u16_cmd(uint8_t cmd, uint16_t val)
{
    uint8_t b[8], p[2] = {(uint8_t)(val & 0xFF), (uint8_t)(val >> 8)};
    uart_write_bytes(RAD_UART_NUM, b, mk_cmd(b, cmd, p, 2));
}

static void send_u8_cmd(uint8_t cmd, uint8_t val)
{
    uint8_t b[8], p[1] = {val};
    uart_write_bytes(RAD_UART_NUM, b, mk_cmd(b, cmd, p, 1));
}

/* Pump service_link until cond becomes true or timeout. Runs in the
 * radar task only. */
static bool wait_for(volatile bool *cond, uint32_t timeout_ms)
{
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    while (esp_timer_get_time() < deadline) {
        service_link();
        if (*cond) return true;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return false;
}

static bool query_cfg_into(radar_cfg_t *c)
{
    s_capture_dst = c;
    s_got_bounds = s_got_cfg = s_got_sensing = false;
    s_capture_cmd = 0x32;
    uart_write_bytes(RAD_UART_NUM, Q_BOUND, sizeof(Q_BOUND));
    bool b1 = wait_for(&s_got_bounds, 400);
    s_capture_cmd = 0x33;
    uart_write_bytes(RAD_UART_NUM, Q_CFG, sizeof(Q_CFG));
    bool b2 = wait_for(&s_got_cfg, 400);
    s_capture_cmd = 0xD0;
    uart_write_bytes(RAD_UART_NUM, SENS_Q, sizeof(SENS_Q));
    bool b3 = wait_for(&s_got_sensing, 400);
    s_capture_cmd = 0;
    c->online = s_online && (b1 || b2);
    return b1 && b2 && b3;
}

static void exec_set_cfg(const radar_set_req_t *r)
{
    if (r->mask & RAD_SET_SENSING) send_u8_cmd(0xD1, r->sensing ? 1 : 0);
    vTaskDelay(pdMS_TO_TICKS(120));
    if (r->mask & RAD_SET_MOT_MIN) send_u16_cmd(0x34, r->mot_min);
    if (r->mask & RAD_SET_MOT_MAX) send_u16_cmd(0xD2, r->mot_max);
    if (r->mask & RAD_SET_MOT_LVL) send_u8_cmd(0x35, (uint8_t)r->mot_lvl);
    if (r->mask & RAD_SET_BHR_MIN) send_u16_cmd(0x3A, r->bhr_min);
    if (r->mask & RAD_SET_BHR_MAX) send_u16_cmd(0x39, r->bhr_max);
    if (r->mask & RAD_SET_BHR_LVL) send_u8_cmd(0x3B, (uint8_t)r->bhr_lvl);
    vTaskDelay(pdMS_TO_TICKS(120));
    if (r->mask & RAD_SET_SAVE) {
        uint8_t b[8];
        uart_write_bytes(RAD_UART_NUM, b, mk_cmd(b, 0x08, (const uint8_t *)"\x01", 1));
        vTaskDelay(pdMS_TO_TICKS(1200));   /* doc: wait >=1 s after save */
    }
}

static void exec_request(void)
{
    switch (s_req.type) {
    case RAD_REQ_GET_CFG:
        s_req.ok = query_cfg_into(&s_req.cfg);
        break;
    case RAD_REQ_SET_CFG:
        exec_set_cfg(&s_req.set);
        s_req.ok = query_cfg_into(&s_req.cfg);
        break;
    case RAD_REQ_RESET:
        /* Ack immediately (queue semantics): the reset sequence itself
         * runs ~5 s, longer than any sane HTTP timeout. */
        s_req.ok = true;
        xSemaphoreGive(s_req_done);
        /* Reset to the module's stored config, then re-apply our
         * standard init (sensing on + distance gates). */
        uart_write_bytes(RAD_UART_NUM, SYSRST, sizeof(SYSRST));
        vTaskDelay(pdMS_TO_TICKS(4000));
        uart_write_bytes(RAD_UART_NUM, SENS_ON, sizeof(SENS_ON));
        vTaskDelay(pdMS_TO_TICKS(200));
        uart_write_bytes(RAD_UART_NUM, BR_MIN, sizeof(BR_MIN));
        vTaskDelay(pdMS_TO_TICKS(200));
        uart_write_bytes(RAD_UART_NUM, MO_MIN, sizeof(MO_MIN));
        vTaskDelay(pdMS_TO_TICKS(200));
        hist_reset();
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_target = (radar_target_t){0};
        xSemaphoreGive(s_lock);
        return;   /* done semaphore already given */
    default:
        break;
    }
    xSemaphoreGive(s_req_done);
}

static const char *state_name(radar_tgt_state_t s)
{
    switch (s) {
    case RADAR_TGT_MOTION:   return "运动";
    case RADAR_TGT_BREATH:   return "呼吸";
    case RADAR_TGT_APPROACH: return "靠近";
    case RADAR_TGT_DEPART:   return "远离";
    default:                 return "无目标";
    }
}

static radar_tgt_state_t decode_state(uint8_t det)
{
    if (det & RADAR_TGT_MOTION) return RADAR_TGT_MOTION;
    if (det & RADAR_TGT_BREATH) return RADAR_TGT_BREATH;
    if (det & RADAR_TGT_APPROACH) return RADAR_TGT_APPROACH;
    if (det & RADAR_TGT_DEPART) return RADAR_TGT_DEPART;
    return RADAR_TGT_NONE;
}

/* ---- Fall-suspect detector v3 (bench-validated 2026-09-07/09) ----
 *
 * The real lying-down signature is BIMODAL RANGE OSCILLATION: a fallen
 * body spans torso(~1.3m) to feet(~2.1m) from the sensor, and the
 * aggregated target hops between body parts every few hundred ms.
 * Standing/sitting reads compact (<30 cm spread); walking sweeps
 * monotonically (few midpoint crossings, drifting median). Detection:
 * over a 4 s ring, range spread >=50 cm, >=4 midpoint crossings
 * (oscillation, not sweep), median stable (<=25 cm drift), preceded by
 * motion — sustained 8 s -> FALL_SUSPECT. Clears when the spread
 * collapses (stood up), sustained motion, or target loss.
 * Weak-feature detector: dialogue verification lives in orchestration. */
#define FALL_WIN_N      80     /* 4 s ring at 20 Hz (was 20 at 5 Hz) */
#define FALL_SPREAD_MM  500
#define FALL_CROSS_MIN  4
#define FALL_MED_DRIFT  300
#define FALL_CONFIRM_MS 2500
#define FALL_CLEAR_MS   5000
#define FALL_CLEAR_V    2
/* R25-P0: 自适应散布阈值 — 远距坐姿散布大，固定 500mm 在 3m+ 误触发 */
#define FALL_ADAPT_FROM_MM  2500   /* 超过此距离启用自适应 */
#define FALL_ADAPT_COEF     18     /* threshold = range_mm × 18/100 */
/* R25-P0: 角度方差 — 躺地目标在身体部位跳变，方位角 std 放大（投票条件非 AND）
 * 协议 angle_val 单位=1°（s16），90a P0 修正（原误标 0.01° 导致 50=永远不触发）
 * 坐姿 std 约 2-3°，躺地跳变估 5-15°，初始 6° 待影子数据校准 */
#define FALL_ANG_STD_MIN    6      /* 度，初始猜测 */

static volatile int s_fall_state = RADAR_FALL_IDLE;
static uint16_t s_fr[FALL_WIN_N];
static int16_t  s_fa[FALL_WIN_N];   /* R25: 角度 ring（协议原始值 s16） */
static uint8_t  s_fst[FALL_WIN_N];
static int64_t  s_ft[FALL_WIN_N];
static int s_fall_n, s_fall_idx;
static int64_t s_fall_qual_us = -1;
static volatile int s_fall_spread;   /* ring spread, mm — >=500 = lying */
static int64_t s_fall_lastqual_us = -1;
static float s_fall_med0;
static int s_fall_clear_v;
static int64_t s_fall_last_us = -1;
/* R25-P1: 躺地进展 — fall_suspect 后目标持续 absent 或 <500mm 达
 * T_total(90s=T_enter 30s+T_confirm 60s) → lying_suspect（视觉确认触发） */
#define LYING_TOTAL_US   90000000LL   /* 90s */
#define LYING_RANGE_MM   500          /* 地面高度（1.5m 安装 ÷ 3） */
static int64_t s_lying_start_us = -1;  /* absent/low 起始时刻 */
static int16_t  s_fall_anchor_az = 0;       /* [0, 360) 触发 fall_suspect 时的房间方位角 */
static uint16_t s_fall_anchor_range_mm = 0; /* 触发 fall_suspect 时的 med(mm) */
static bool     s_fall_anchor_valid = false;

static int fall_near_gate_mm(void)
{
    const uint16_t mh_cm = mode_manager_get_mount_height_cm();
    if (!mh_cm) return 0;
    int h_mm = (int)mh_cm * 10;
    int g = h_mm * 9 / 10;
    int ga = h_mm - 150;
    return (ga < g) ? ga : g;
}

static void fall_clear_anchor(void)
{
    s_fall_anchor_az = 0;
    s_fall_anchor_range_mm = 0;
    s_fall_anchor_valid = false;
}

static void fall_reset(void)
{
    s_fall_n = 0;
    s_fall_idx = 0;
    s_fall_qual_us = -1;
    s_fall_clear_v = 0;
    fall_clear_anchor();
}

int radar_get_fall_state(void)
{
    return s_fall_state;
}

int radar_get_spread_mm(void)
{
    return s_fall_spread;
}

static void fall_fire(int16_t range_cm, int16_t ang, uint8_t rbc,
                      int16_t spread_mm, int16_t runs)
{
    s_fall_state = RADAR_FALL_SUSPECT;
    s_fall_clear_v = 0;
    s_lying_start_us = -1;   /* R25-P1: 重置躺地计时 */
    int16_t az = (int16_t)(RADAR_AZ_OFFSET_DEG + RADAR_AZ_SCALE * (float)ang);
    while (az < 0) az += 360;
    while (az >= 360) az -= 360;
    s_fall_anchor_az = az;
    s_fall_anchor_range_mm = (uint16_t)(range_cm > 0 ? range_cm * 10 : 0);
    s_fall_anchor_valid = true;
    if (mode_manager_get_fall_shadow()) {
        /* R25-P0 影子模式（3-7 天系数采集期）：判定照跑，事件不进告警链，
         * 证据发 shadow topic 供离线定分位数 */
        char sj[192], st[64];
        snprintf(st, sizeof(st), "%s/neck/radar_shadow", mqtt_publisher_prefix());
        snprintf(sj, sizeof(sj),
                 "{\"ev\":\"fall_suspect\",\"range_cm\":%d,\"az\":%d,"
                 "\"conf\":%u,\"spread\":%d,\"runs\":%d}",
                 range_cm, az, rbc, spread_mm, runs);
        mqtt_publisher_publish_raw(st, sj, 0, 0);
        ESP_LOGW(TAG, "FALL SUSPECT (shadow, suppressed): %ucm",
                 (unsigned)range_cm);
        return;
    }
    /* docs/52 P0-1: single push carries the radar conf (rbc) and the
     * qualifying spread/runs — MQTT publish rides the evlog mirror path
     * inside events.c (same-critical-section requirement). */
    events_push_diag(AEVT_FALL_SUSPECT, range_cm, az, rbc, spread_mm, runs);
    ESP_LOGW(TAG, "FALL SUSPECT: bimodal oscillation confirmed (%ucm)",
             (unsigned)range_cm);
}

/* Runs in the radar task on every published 0x30 sample (20 Hz). */
static void fall_feed(bool valid, radar_tgt_state_t st,
                      uint16_t rmm, int16_t ang, uint8_t rbc,
                      uint8_t angle_conf)
{
    int64_t now = esp_timer_get_time();

    if (!mode_manager_get_fall_detect()) {
        if (s_fall_state == RADAR_FALL_SUSPECT) {
            events_push(AEVT_FALL_CLEAR, 0, 0);
        }
        s_fall_state = RADAR_FALL_IDLE;
        fall_reset();
        return;
    }

    /* Clean samples only; the ring keeps updating even while latched so
     * the clear decision sees the current body geometry. */
    if (!valid || rbc < 12) {
        if (s_fall_state == RADAR_FALL_SUSPECT && valid &&
            now - s_fall_last_us > 95000000LL) {   /* R25-P1: 10s→95s, 让 lying(90s) 先跑完 */
            s_fall_state = RADAR_FALL_IDLE;
            fall_reset();
            s_lying_start_us = -1;
            events_push(AEVT_FALL_CLEAR, 0, 0);
            ESP_LOGI(TAG, "FALL CLEAR (target lost)");
        }
        /* R25-P1: 躺地检测已挪至 radar_task 主循环（无帧时不进此处） */
        if (!valid) s_fall_last_us = now;   /* keep gap clock running */
        /* R25-P1 丢失→重建签名需要无目标时段数据：absent 也 10s 一报 */
        static int64_t s_last_absent_us = 0;
        static uint8_t s_absent_cnt = 0;
        if (now - s_last_absent_us >= 1000000LL) {
            s_last_absent_us = now;
            if (++s_absent_cnt >= 10 && mode_manager_get_fall_shadow()) {
                s_absent_cnt = 0;
                char sj[96], st[64];
                snprintf(st, sizeof(st), "%s/neck/radar_shadow",
                         mqtt_publisher_prefix());
                snprintf(sj, sizeof(sj),
                         "{\"ev\":\"absent\",\"lowconf\":%s}",
                         valid ? "true" : "false");
                mqtt_publisher_publish_raw(st, sj, 0, 0);
            }
        }
        return;
    }

    if (s_fall_state == RADAR_FALL_SUSPECT) {
        /* R25-P1 + docs/100 E-1: 低距离躺地统一维持 LYING_RANGE_MM(500) */
        if (rmm < LYING_RANGE_MM) {
            if (s_lying_start_us < 0) s_lying_start_us = now;
            if (now - s_lying_start_us >= LYING_TOTAL_US) {
                int16_t dur_s = (int16_t)((now - s_lying_start_us) / 1000000LL);
                int16_t out_az = s_fall_anchor_valid ? s_fall_anchor_az
                                                     : (int16_t)s_target.azimuth_deg;
                events_push_diag(AEVT_LYING_SUSPECT,
                                 (int16_t)(rmm / 10), out_az, rbc, dur_s, 1);
                ESP_LOGW(TAG, "LYING SUSPECT (low %dmm az=%d° for %ds)",
                         rmm, out_az, dur_s);
                s_fall_state = RADAR_FALL_IDLE;
                fall_reset();
                s_lying_start_us = -1;
                return;
            }
        } else if (rmm > 800) {
            s_lying_start_us = -1;   /* 目标回正常高度：重置躺地计时 */
        }
        s_fr[s_fall_idx] = rmm;
        s_fa[s_fall_idx] = (angle_conf >= 8) ? ang : 0x7FFF;
        s_fst[s_fall_idx] = (uint8_t)st;
        s_ft[s_fall_idx] = now;
        s_fall_idx = (s_fall_idx + 1) % FALL_WIN_N;
        if (s_fall_n < FALL_WIN_N) s_fall_n++;
        if (s_fall_n == FALL_WIN_N &&
            now - s_ft[s_fall_idx] >= 3000000LL) {
            uint16_t mn = 0xFFFF, mx = 0;
            int motion_cnt = 0;
            for (int i = 0; i < FALL_WIN_N; i++) {
                if (s_fr[i] < mn) mn = s_fr[i];
                if (s_fr[i] > mx) mx = s_fr[i];
                if (s_fst[i] == RADAR_TGT_MOTION) motion_cnt++;
            }
            /* Upright-and-moving again: body compact + real motion. A
             * lying body keeps a >50cm spread no matter how its parts
             * flip between motion/breath states. */
            s_fall_spread = mx - mn;
            if (mx - mn < 350 && motion_cnt >= 4) {
                s_fall_state = RADAR_FALL_IDLE;
                fall_reset();
                s_lying_start_us = -1;
                events_push_diag(AEVT_FALL_CLEAR, 0, 0, rbc,
                                 (int16_t)(mx - mn), -1);
                ESP_LOGI(TAG, "FALL CLEAR (upright, spread=%d)", mx - mn);
            }
        }
        s_fall_last_us = now;
        return;
    }
    if (s_fall_last_us > 0 && now - s_fall_last_us > 5000000LL)
        fall_reset();                  /* long gap: restart the window */
    s_fall_last_us = now;

    /* push into the ring — P1-2: 低置信角度不进方差计算（协议 angle_conf<8
     * 可能不准），用哨兵值标记跳过 */
    s_fr[s_fall_idx] = rmm;
    s_fa[s_fall_idx] = (angle_conf >= 8) ? ang : 0x7FFF;
    s_fst[s_fall_idx] = (uint8_t)st;
    s_ft[s_fall_idx] = now;
    s_fall_idx = (s_fall_idx + 1) % FALL_WIN_N;
    if (s_fall_n < FALL_WIN_N) s_fall_n++;
    if (s_fall_n < FALL_WIN_N) { s_fall_spread = 0; return; }

    /* window must span ~4 s (guard against bursty replies) */
    if (now - s_ft[s_fall_idx] < 3000000LL) return;

    uint16_t mn = 0xFFFF, mx = 0;
    bool any_motion = false;
    for (int i = 0; i < FALL_WIN_N; i++) {
        if (s_fr[i] < mn) mn = s_fr[i];
        if (s_fr[i] > mx) mx = s_fr[i];
        if (s_fst[i] == RADAR_TGT_MOTION) any_motion = true;
    }
    float mid = (mn + mx) / 2.0f;
    int spread = mx - mn;
    s_fall_spread = spread;

    /* midpoint crossings — P1-1: 20Hz 下 1 帧=50ms，run_len>=4 恢复 5Hz 时代
     * run_len>=1 的 200ms 去抖语义（同一物理场景帧数翻 4 倍不翻判别力） */
    int runs = 0, last_side = 0, run_len = 0;
    for (int i = 0; i < FALL_WIN_N; i++) {
        int side = s_fr[i] > mid ? 1 : (s_fr[i] < mid ? -1 : 0);
        if (side == 0) side = last_side;
        if (side != last_side && last_side != 0 && run_len >= 4) runs++;
        if (side != 0) { if (side != last_side) run_len = 1; else run_len++; }
        if (side != 0) last_side = side;
    }

    /* median of the window (small n: insertion sort a copy) */
    uint16_t tmp[FALL_WIN_N];
    memcpy(tmp, s_fr, sizeof(tmp));
    for (int i = 1; i < FALL_WIN_N; i++) {
        uint16_t k = tmp[i]; int j = i - 1;
        while (j >= 0 && tmp[j] > k) { tmp[j+1] = tmp[j]; j--; }
        tmp[j+1] = k;
    }
    float med = tmp[FALL_WIN_N / 2];

    /* R25-P0: 距离自适应散布阈值 — 3.3m 坐姿散布 30-50cm 卡 500mm 线；
     * 自适应后 3.3m 阈值=594mm，坐姿不再触发；躺地 80-150cm 仍远超 */
    int spread_threshold = FALL_SPREAD_MM;
    if (med > FALL_ADAPT_FROM_MM) {
        spread_threshold = (int)(med * FALL_ADAPT_COEF) / 100;
        if (spread_threshold < FALL_SPREAD_MM) spread_threshold = FALL_SPREAD_MM;
    }
    /* 98 ② 高度归一（docs/98 v1.1，k=0.65 起步）：躺地身体径向斜距跨度
     * span=√(h²+1.7²)−h；阈值=k×span，与 R25 自适应取大。h 未配置(0)跳过。
     * h≥1.7 时 k×span<500 → max 自动维持 500（"只紧不松"边界）。 */
    const uint16_t mh_cm = mode_manager_get_mount_height_cm();
    if (mh_cm) {
        const float h_m = mh_cm / 100.0f;
        const float span_mm = (sqrtf(h_m * h_m + 1.7f * 1.7f) - h_m) * 1000.0f;
        int ht = (int)(span_mm * 0.65f);
        if (ht > spread_threshold) spread_threshold = ht;
    }

    /* R25-P0: 角度方差（90a 修正版）— 协议 angle_val 单位=1°；跳过 P1-2
     * 哨兵值（angle_conf<8 的不可信样本）；作为 crossings 的 OR 替代 */
    float ang_sum = 0;
    int ang_n = 0;
    for (int i = 0; i < FALL_WIN_N; i++) {
        if (s_fa[i] != 0x7FFF) { ang_sum += (float)s_fa[i]; ang_n++; }
    }
    if (ang_n < FALL_WIN_N / 2) {
        ang_n = 0;   /* 有效角度样本不足半窗 → 方差不可信 → 禁用此分支 */
    }
    float ang_mean = ang_n ? ang_sum / ang_n : 0;
    float ang_var = 0;
    for (int i = 0; ang_n && i < FALL_WIN_N; i++) {
        if (s_fa[i] == 0x7FFF) continue;
        float d = (float)s_fa[i] - ang_mean;
        ang_var += d * d;
    }
    int16_t ang_std = ang_n ?
        (int16_t)__builtin_sqrtf(ang_var / ang_n) : 0;

    int near_gate_mm = fall_near_gate_mm();
    bool near_field = (near_gate_mm > 0) && (med < (float)near_gate_mm);

    /* docs/100 F-3: 按 R25 结论删除已证伪的 ang_std OR 入口 */
    bool qualify = !near_field && spread >= spread_threshold && any_motion &&
                   runs >= FALL_CROSS_MIN;
    if (qualify && s_fall_qual_us < 0) {
        /* R25 影子日志：正样本特征值 */
        ESP_LOGI(TAG, "fall feat(+): med=%.0fmm spread=%d(th=%d) runs=%d "
                 "ang_std=%d(ang_n=%d) conf=%u — qualifying",
                 (double)med, spread, spread_threshold, runs, ang_std,
                 ang_n, rbc);
    }
    if (qualify) {
        s_fall_lastqual_us = now;
        if (s_fall_qual_us < 0) {
            s_fall_qual_us = now;
            s_fall_med0 = med;
            ESP_LOGI(TAG, "fall: bimodal burst spread=%dmm runs=%d — confirming",
                     spread, runs);
        } else if (fabsf(med - s_fall_med0) <= FALL_MED_DRIFT &&
                   now - s_fall_qual_us >= FALL_CONFIRM_MS * 1000LL) {
            fall_fire((int16_t)(med / 10),
                      (int16_t)s_target.angle_filt_deg, rbc,
                      (int16_t)spread, (int16_t)runs);
            return;
        } else if (fabsf(med - s_fall_med0) > FALL_MED_DRIFT) {
            /* clusters moving (pacing, not lying) — restart confirm */
            s_fall_qual_us = now;
            s_fall_med0 = med;
        }
    } else if (s_fall_lastqual_us > 0 &&
               now - s_fall_lastqual_us > 3000000LL) {
        /* the burst is transient: only fully reset after 3 s of quiet.
         * The settle onto one body part afterwards is expected and must
         * not abort an in-progress confirmation. */
        s_fall_qual_us = -1;
        s_fall_lastqual_us = -1;
    }

    /* P1-3: 1Hz 负样本遥测 — 校准阈值的"米缸"（90a）：
     * 正常场景（坐/走/站）的特征分布，与正样本对照才能定分位数 */
    static int64_t s_last_telemetry_us = 0;
    static uint8_t s_tel_cnt = 0;
    if (now - s_last_telemetry_us >= 1000000LL) {
        s_last_telemetry_us = now;
        ESP_LOGI(TAG, "fall feat(-): n=%d med=%.0fmm spread=%d(th=%d) "
                 "runs=%d ang_std=%d(ang_n=%d) conf=%u%s",
                 s_fall_n, (double)med, spread, spread_threshold, runs,
                 ang_std, ang_n, rbc, qualify ? " [Q]" : "");
        /* R25-P0: 每 10s 聚合一份上 shadow topic（宿主收 3-7 天定分位数；
         * 1Hz 全量只在串口，MQTT 载 1/10 防刷 broker）
         * 11-23 系数定型后：仅 fall_shadow=true（标定模式）时上遥测，
         * 正常运营零流量（~10k 行/天→0） */
        if (++s_tel_cnt >= 10 && mode_manager_get_fall_shadow()) {
            s_tel_cnt = 0;
            char sj[224], st[64];
            snprintf(st, sizeof(st), "%s/neck/radar_shadow",
                     mqtt_publisher_prefix());
            snprintf(sj, sizeof(sj),
                     "{\"ev\":\"feat\",\"n\":%d,\"med\":%.0f,\"spread\":%d,"
                     "\"th\":%d,\"runs\":%d,\"ang_std\":%d,\"ang_n\":%d,"
                     "\"conf\":%u,\"q\":%s,\"sh\":%s}",
                     s_fall_n, (double)med, spread, spread_threshold, runs,
                     ang_std, ang_n, rbc,
                     qualify ? "true" : "false",
                     mode_manager_get_fall_shadow() ? "true" : "false");
            mqtt_publisher_publish_raw(st, sj, 0, 0);
        }
    }
}

/* Raw angles scatter ±20°+ while the target moves/speaks (torso sway +
 * multipath); confidence-qualified still frames are stable. Median of the
 * last RAD_ANG_HIST qualified samples gives a usable azimuth for fusion. */
#define RAD_ANG_HIST 5
static int16_t s_ang_hist[RAD_ANG_HIST];
static uint8_t s_ang_hist_n;

static int16_t median_hist(void)
{
    int16_t tmp[RAD_ANG_HIST];
    memcpy(tmp, s_ang_hist, s_ang_hist_n * sizeof(int16_t));
    for (uint8_t i = 1; i < s_ang_hist_n; i++) {
        int16_t k = tmp[i];
        int8_t j = i - 1;
        while (j >= 0 && tmp[j] > k) { tmp[j + 1] = tmp[j]; j--; }
        tmp[j + 1] = k;
    }
    return tmp[s_ang_hist_n / 2];
}

static void hist_reset(void)
{
    s_ang_hist_n = 0;
}

static void publish(uint8_t det_result, uint16_t range_mm, int16_t angle_deg,
                    uint8_t rb_conf, uint8_t angle_conf, uint32_t frame_idx)
{
    bool was_valid;
    radar_tgt_state_t was_state;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    was_valid = s_target.valid;
    was_state = s_target.state;
    s_target.valid = det_result != 0;
    s_target.det_result = det_result;
    s_target.state = decode_state(det_result);
    s_target.range_mm = range_mm;
    s_target.angle_deg = angle_deg;
    if (det_result && rb_conf >= 12 && angle_conf >= 8) {
        if (s_ang_hist_n < RAD_ANG_HIST) {
            s_ang_hist[s_ang_hist_n++] = angle_deg;
        } else {
            memmove(s_ang_hist, s_ang_hist + 1, (RAD_ANG_HIST - 1) * sizeof(int16_t));
            s_ang_hist[RAD_ANG_HIST - 1] = angle_deg;
        }
    }
    s_target.filt_n = s_ang_hist_n;
    s_target.angle_filt_deg = s_ang_hist_n ? median_hist() : angle_deg;
    float az = RADAR_AZ_OFFSET_DEG + RADAR_AZ_SCALE * (float)s_target.angle_filt_deg;
    if (az < 0) az += 360;
    if (az >= 360) az -= 360;
    s_target.azimuth_deg = az;
    s_target.rb_conf = rb_conf;
    s_target.angle_conf = angle_conf;
    s_target.frame_idx = frame_idx;
    s_target.last_seen_ms = esp_timer_get_time() / 1000;
    xSemaphoreGive(s_lock);

    fall_feed(det_result != 0, s_target.state, range_mm, angle_deg, rb_conf,
              angle_conf);

    if (was_valid != s_target.valid) {
        if (s_target.valid) {
            events_push(AEVT_TARGET_ENTER, (int16_t)s_target.azimuth_deg,
                        (int16_t)(range_mm / 10));
        } else {
            events_push(AEVT_TARGET_LEAVE, (int16_t)s_target.azimuth_deg, 0);
        }
    }

    /* docs/48 Tier 1: presence-zone edges → MQTT (independent of the REST
     * event ring above — zone events only leave the device via broker). */
    zone_edge_t ze = zone_sm_feed(det_result != 0, range_mm, rb_conf,
                                  s_target.last_seen_ms);
    if (ze == ZONE_EDGE_ENTER) {
        mqtt_publish_event(MQTT_EVT_ZONE_ENTER, range_mm,
                           (int16_t)s_target.azimuth_deg, rb_conf);
        radar_turn_on_enter();   /* 97：本地反射（MQTT 照发给 CAM） */
    } else if (ze == ZONE_EDGE_LEAVE) {
        mqtt_publish_event(MQTT_EVT_ZONE_LEAVE, 0,
                           (int16_t)s_target.azimuth_deg, 0);
        radar_turn_on_leave();
    }
    radar_turn_tick();
    if (was_valid != s_target.valid || was_state != s_target.state) {
        ESP_LOGI(TAG, "%s: %s range=%umm angle=%+d° filt=%+d° az=%.0f° conf=%u/%u",
                 s_target.valid ? "target" : "cleared",
                 state_name(s_target.state),
                 s_target.valid ? range_mm : 0, s_target.valid ? angle_deg : 0,
                 s_target.valid ? s_target.angle_filt_deg : 0,
                 s_target.valid ? s_target.azimuth_deg : 0.0f,
                 rb_conf, angle_conf);
    }
}

static void handle_reply(const uint8_t *cmd_pos, uint8_t plen)
{
    /* cmd_pos[0]=CMD, cmd_pos[1]=PARAMLEN, params at cmd_pos+2 */
    uint8_t cmd = cmd_pos[0];
    c_reply++;

    if (cmd == 0x30 && plen >= 20) {
        const uint8_t *f = cmd_pos + 2;
        c_30++;
        publish(f[1],                   /* det_result */
                rd_u16(f + 2),          /* range */
                rd_s16(f + 4),          /* angle */
                f[14],                  /* rb_conf */
                f[15],                  /* angle_conf */
                rd_u32(f + 16));        /* frame_idx */
    } else if (cmd == 0xFE && !s_ver_ok && plen >= 8) {
        s_ver_ok = true;
        ESP_LOGI(TAG, "online: SDK v%d.%d.%d HW v%d.%d",
                 cmd_pos[2], cmd_pos[3], cmd_pos[4], cmd_pos[7], cmd_pos[8]);
    } else if (cmd == 0x32 && plen >= 14) {
        const uint8_t *f = cmd_pos + 2;  /* u16s, cm */
        ESP_LOGI(TAG, "bounds(cm): mot %u-%u micro %u-%u bhr %u-%u",
                 rd_u16(f), rd_u16(f + 2), rd_u16(f + 4),
                 rd_u16(f + 6), rd_u16(f + 8), rd_u16(f + 10));
        if (s_capture_cmd == 0x32 && s_capture_dst) {
            radar_cfg_t *c = s_capture_dst;
            c->b_mot_min = rd_u16(f);      c->b_mot_max = rd_u16(f + 2);
            c->b_micro_min = rd_u16(f + 4); c->b_micro_max = rd_u16(f + 6);
            c->b_bhr_min = rd_u16(f + 8);  c->b_bhr_max = rd_u16(f + 10);
            s_got_bounds = true;
        }
    } else if (cmd == 0x33 && plen >= 18) {
        const uint8_t *f = cmd_pos + 2;  /* 6 u16 cm + 3 u16 levels */
        ESP_LOGI(TAG, "cfg(cm): mot %u-%u micro %u-%u bhr %u-%u lvl %u/%u/%u",
                 rd_u16(f), rd_u16(f + 2), rd_u16(f + 4), rd_u16(f + 6),
                 rd_u16(f + 8), rd_u16(f + 10),
                 rd_u16(f + 12), rd_u16(f + 14), rd_u16(f + 16));
        if (s_capture_cmd == 0x33 && s_capture_dst) {
            radar_cfg_t *c = s_capture_dst;
            c->mot_min = rd_u16(f);       c->mot_max = rd_u16(f + 2);
            c->micro_min = rd_u16(f + 4); c->micro_max = rd_u16(f + 6);
            c->bhr_min = rd_u16(f + 8);   c->bhr_max = rd_u16(f + 10);
            c->mot_lvl = rd_u16(f + 12);  c->micro_lvl = rd_u16(f + 14);
            c->bhr_lvl = rd_u16(f + 16);
            s_got_cfg = true;
        }
    } else if (cmd == 0xD0 && plen >= 1) {
        if (s_capture_cmd == 0xD0 && s_capture_dst) {
            s_capture_dst->sensing = cmd_pos[2] != 0;
            s_got_sensing = true;
        }
    }
}

/* Walk the accumulator, extracting complete 0x59 reply frames. */
static void parse_frames(void)
{
    size_t i = 0;
    while (i < s_len) {
        if (s_acc[i] != 0x59) { c_stray++; i++; continue; }
        if (i + 3 > s_len) break;
        uint8_t plen = s_acc[i + 2];
        size_t total = 3u + plen + 2u;
        if (i + total > s_len) break;
        uint16_t sum = 0;
        for (size_t k = 0; k < 3u + plen; k++) sum += s_acc[i + k];
        if (sum == rd_u16(&s_acc[i + 3 + plen])) {
            handle_reply(&s_acc[i + 1], plen);
            i += total;
        } else { c_bad_ck++; i++; }
    }
    if (i) { memmove(s_acc, s_acc + i, s_len - i); s_len -= i; }
}

/* Non-blocking: drain UART + parse. Returns true if any valid reply arrived. */
static bool service_link(void)
{
    uint32_t replies_before = c_reply;
    size_t room = RAD_ACC_MAX - s_len;
    if (!room) { s_len = 0; c_stray += RAD_ACC_MAX; }
    int n = uart_read_bytes(RAD_UART_NUM, s_acc + s_len, room, pdMS_TO_TICKS(20));
    if (n > 0) { s_len += (size_t)n; c_rx += (uint32_t)n; }
    parse_frames();
    return c_reply > replies_before;
}

static bool wait_reply(uint32_t timeout_ms)
{
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    while (esp_timer_get_time() < deadline) {
        if (service_link() && s_ver_ok) return true;
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    return false;
}

/* Full bring-up: version handshake (+baud self-heal), sensing on,
 * distance gates, save, system reset, config readback. Idempotent —
 * also used by the offline auto-recovery loop. */
static void bring_up(bool save)
{
    for (int i = 0; i < RAD_INIT_RETRIES && !s_ver_ok; i++) {
        uart_write_bytes(RAD_UART_NUM, VER_REQ, sizeof(VER_REQ));
        wait_reply(500);
    }

    /* Baud self-heal: if the module sits at its factory 921600 (seen
     * after config-flash writes), switch it back to 115200 and
     * re-verify before continuing. */
    if (!s_ver_ok) {
        ESP_LOGW(TAG, "no reply at %d — trying 921600 recovery", RAD_BAUD);
        uart_set_baudrate(RAD_UART_NUM, 921600);
        uart_flush_input(RAD_UART_NUM);
        for (int i = 0; i < 3 && !s_ver_ok; i++) {
            uart_write_bytes(RAD_UART_NUM, BAUD_115200, sizeof(BAUD_115200));
            vTaskDelay(pdMS_TO_TICKS(300));
            uart_write_bytes(RAD_UART_NUM, VER_REQ, sizeof(VER_REQ));
            wait_reply(400);
        }
        uart_set_baudrate(RAD_UART_NUM, RAD_BAUD);
        uart_flush_input(RAD_UART_NUM);
        if (s_ver_ok) {
            s_ver_ok = false;
            for (int i = 0; i < 3 && !s_ver_ok; i++) {
                uart_write_bytes(RAD_UART_NUM, VER_REQ, sizeof(VER_REQ));
                wait_reply(400);
            }
            ESP_LOGI(TAG, "baud recovery %s",
                     s_ver_ok ? "OK (radar back at 115200)" : "FAILED");
        } else {
            ESP_LOGW(TAG, "radar silent at 921600 too — continuing, "
                     "will keep polling at %d", RAD_BAUD);
        }
    }
    if (!s_ver_ok)
        ESP_LOGW(TAG, "no version reply — continuing, will keep polling");
    uart_write_bytes(RAD_UART_NUM, SENS_ON, sizeof(SENS_ON));
    vTaskDelay(pdMS_TO_TICKS(200));
    uart_write_bytes(RAD_UART_NUM, BR_MIN, sizeof(BR_MIN));
    vTaskDelay(pdMS_TO_TICKS(200));
    uart_write_bytes(RAD_UART_NUM, MO_MIN, sizeof(MO_MIN));
    vTaskDelay(pdMS_TO_TICKS(200));
    if (save) {
        uart_write_bytes(RAD_UART_NUM, SAVE, sizeof(SAVE));
        vTaskDelay(pdMS_TO_TICKS(1200));
    }
    uart_write_bytes(RAD_UART_NUM, SYSRST, sizeof(SYSRST));
    ESP_LOGI(TAG, "radar reset to apply distance config (mot>=50cm bhr>=80cm)");
    vTaskDelay(pdMS_TO_TICKS(4000));
    uart_write_bytes(RAD_UART_NUM, Q_BOUND, sizeof(Q_BOUND));
    vTaskDelay(pdMS_TO_TICKS(200));
    uart_write_bytes(RAD_UART_NUM, Q_CFG, sizeof(Q_CFG));
    vTaskDelay(pdMS_TO_TICKS(200));
    service_link();
    s_online = true;
}

static void radar_task(void *arg)
{
    (void)arg;
    int64_t last_poll = 0, last_stats = 0;
    uint32_t miss = 0;

    bring_up(true);

    while (1) {
        /* Execute a posted configuration request (UART stays in this
         * task). Polling pauses for the duration — bounded by the
         * request type (GET ~1.2 s, SET ~2.5 s, RESET ~5 s). */
        if (s_req_pending) {
            exec_request();
        }

        int64_t now = esp_timer_get_time();

        /* R25-P1: 躺地进展检查 — 独立于帧接收（雷达无目标不发帧，
         * fall_feed 不可达；此处每循环查一次，AT6010 无目标=absent） */
        if (s_fall_state == RADAR_FALL_SUSPECT && s_online) {
            if (!s_target.valid || s_target.range_mm < LYING_RANGE_MM) {
                if (s_lying_start_us < 0) {
                    s_lying_start_us = now;
                    ESP_LOGI(TAG, "lying timer start (absent/low)");
                }
                if (now - s_lying_start_us >= LYING_TOTAL_US) {
                    int16_t absent_s =
                        (int16_t)((now - s_lying_start_us) / 1000000LL);
                    int16_t range_cm = (s_target.valid && s_target.range_mm > 0)
                        ? (int16_t)(s_target.range_mm / 10)
                        : (int16_t)(s_fall_anchor_range_mm / 10);
                    int16_t out_az = s_fall_anchor_valid
                        ? s_fall_anchor_az : (int16_t)s_target.azimuth_deg;
                    events_push_diag(AEVT_LYING_SUSPECT, range_cm, out_az,
                                     s_target.valid ? s_target.rb_conf : 0,
                                     absent_s, s_target.valid ? 1 : 0);
                    ESP_LOGW(TAG, "LYING SUSPECT (%s, %ds, range=%dcm az=%d°)",
                             s_target.valid ? "low_range" : "absent",
                             absent_s, range_cm, out_az);
                    s_fall_state = RADAR_FALL_IDLE;
                    fall_reset();
                    s_lying_start_us = -1;
                }
            } else if (s_target.valid && s_target.range_mm > 800) {
                s_lying_start_us = -1;   /* 目标回正常高度 */
            }
        }

        if (now - last_poll >= RAD_POLL_MS * 1000LL) {
            uart_write_bytes(RAD_UART_NUM, DET_Q, sizeof(DET_Q));
            last_poll = now;
            if (service_link()) {
                miss = 0;
            } else {
                /* Give the reply the remainder of this cycle to land. */
                bool late = false;
                int64_t give = now + RAD_POLL_MS * 1000LL;
                while (esp_timer_get_time() < give) {
                    if (service_link()) { late = true; break; }
                    vTaskDelay(pdMS_TO_TICKS(20));
                }
                if (late) miss = 0; else miss++;
            }
            bool was_online = s_online;
            s_online = miss < RAD_OFFLINE_MISS;
            if (was_online && !s_online) {
                ESP_LOGW(TAG, "OFFLINE (%u polls unanswered) — degrading", miss);
                events_push(AEVT_RADAR_OFFLINE, 0, 0);
                /* Tear down any in-zone state first so consumers see the
                 * trailing zone_leave before radar_offline (docs/48 §5.3). */
                if (zone_sm_reset() == ZONE_EDGE_LEAVE) {
                    mqtt_publish_event(MQTT_EVT_ZONE_LEAVE, 0, 0, 0);
                }
                mqtt_publish_event(MQTT_EVT_RADAR_OFFLINE, 0, 0, 0);
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_target.valid = false;
                s_target.state = RADAR_TGT_NONE;
                s_target.range_mm = 0;
                s_target.angle_deg = 0;
                s_target.angle_filt_deg = 0;
                s_target.filt_n = 0;
                hist_reset();
                s_target.rb_conf = 0;
                s_target.angle_conf = 0;
                xSemaphoreGive(s_lock);
            } else if (!was_online && s_online) {
                ESP_LOGI(TAG, "back ONLINE");
                events_push(AEVT_RADAR_ONLINE, 0, 0);
                mqtt_publish_event(MQTT_EVT_RADAR_ONLINE, 0, 0, 0);
            }

            /* Auto-recovery: this module has a recurring hung state
             * (silent at every baud; seen at boot twice). Re-running the
             * full bring-up — SYSRST included — has revived it every
             * time. First retry after 15 s offline, then every 30 s. */
            static int64_t offline_since_us = -1;
            static int64_t last_recover_us = -60000000;
            if (!s_online) {
                if (offline_since_us < 0) offline_since_us = now;
                if (now - offline_since_us > 15000000LL &&
                    now - last_recover_us > 30000000LL) {
                    ESP_LOGW(TAG, "offline %.0fs — running auto-recovery",
                             (float)((now - offline_since_us) / 1000000));
                    last_recover_us = now;
                    s_ver_ok = false;
                    bring_up(true);
                    offline_since_us = -1;
                }
            } else {
                offline_since_us = -1;
            }
            c_miss = miss;
        } else {
            service_link();
        }

        if (now - last_stats >= 5000 * 1000LL) {
            radar_target_t t;
            radar_get_target(&t);

            /* Long-stillness care alarm (US-009). Alarm: target present
             * with no sustained motion for still_min. Activity (resets
             * timer / clears alarm): sustained MOTION state (2+ ticks,
             * any range — the aggregated target reports hands during
             * voluntary movement, so range attribution is unreliable),
             * speech (confident DOA), torso position change (breath
             * anchor shift >15 cm), or the person leaving.
             *
             * Known limitation: in a multi-reflector scene (desk with
             * phantom/hand motion source) the alarm effectively stays
             * off — correct, since that scene is continuously "moving".
             * The care scenario (chair/bed, single person) is the target.
             * Disabled when still_min == 0 (default). */
            static int64_t last_motion_us = -1;
            static int64_t target_gone_us = -1;
            static uint8_t motion_votes = 0;
            static bool still_fired = false;
            static int16_t breath_anchor_cm = -1;
            if (last_motion_us < 0) last_motion_us = now;   /* boot */

#define STILL_RECOVER(why) do {                                        \
        still_fired = false;                                           \
        last_motion_us = now;    /* restart clock on ANY recovery */   \
        events_push(AEVT_STILL_RECOVER, (int16_t)t.azimuth_deg, 0);    \
        ESP_LOGI(TAG, "still alarm cleared (%s)", why);                \
    } while (0)

            int16_t range_cm = (int16_t)(t.range_mm / 10);
            bool consumed_sound = false;
            if (s_sound_activity) {           /* speech beats everything */
                s_sound_activity = false;
                consumed_sound = true;
                if (still_fired) STILL_RECOVER("speech");
                else last_motion_us = now;
            }

            if (t.valid) {
                target_gone_us = -1;
                if (t.state == RADAR_TGT_BREATH) {
                    if (breath_anchor_cm < 0) {
                        breath_anchor_cm = range_cm;
                    } else {
                        if (still_fired &&
                            (range_cm > breath_anchor_cm + 15 ||
                             range_cm < breath_anchor_cm - 15)) {
                            STILL_RECOVER("position change");
                        }
                        /* slow anchor follow for breathing wander */
                        breath_anchor_cm =
                            (int16_t)((breath_anchor_cm * 7 + range_cm * 3) / 10);
                    }
                }
                if (t.state == RADAR_TGT_MOTION) {
                    if (motion_votes < 5) motion_votes++;
                } else if (motion_votes) {
                    motion_votes--;
                }
                if (motion_votes >= 2) {
                    last_motion_us = now;
                    if (still_fired) STILL_RECOVER("motion");
                }
            } else {
                if (target_gone_us < 0) target_gone_us = now;
                if (now - target_gone_us > 10 * 1000000LL) {
                    if (still_fired) STILL_RECOVER("left");
                    breath_anchor_cm = -1;
                }
            }

            uint16_t still_min = mode_manager_get_still_min();
            if (still_min > 0 && t.valid && !still_fired && !consumed_sound &&
                now - last_motion_us >= (int64_t)still_min * 60 * 1000000LL) {
                still_fired = true;
                events_push_diag(AEVT_STILL_ALARM, (int16_t)(t.range_mm / 10),
                                 (int16_t)t.azimuth_deg, t.rb_conf, -1, -1);
                ESP_LOGW(TAG, "STILL ALARM: no movement for %u min "
                         "(range=%ucm az=%.0f°)", still_min,
                         t.range_mm / 10, t.azimuth_deg);
            }
#undef STILL_RECOVER

            ESP_LOGI(TAG, "[5s] online=%d tgt=%d(%s) range=%umm angle=%+d° "
                     "filt=%+d° az=%.0f° conf=%u/%u rx=%uB r30=%u miss=%u bad_ck=%u stray=%u "
                     "heap=%u/%u",
                     s_online, t.valid, state_name(t.state),
                     t.valid ? t.range_mm : 0, t.valid ? t.angle_deg : 0,
                     t.valid ? t.angle_filt_deg : 0,
                     t.valid ? t.azimuth_deg : 0.0f,
                     t.rb_conf, t.angle_conf,
                     c_rx, c_30, c_miss, c_bad_ck, c_stray,
                     (unsigned)esp_get_free_heap_size(),
                     (unsigned)esp_get_minimum_free_heap_size());
            c_rx = c_30 = 0;
            last_stats = now;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void radar_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    s_req_lock = xSemaphoreCreateMutex();
    s_req_done = xSemaphoreCreateBinary();
    s_req_pending = false;

    const uart_config_t cfg = {
        .baud_rate = RAD_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(RAD_UART_NUM, RAD_RX_BUF, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(RAD_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(RAD_UART_NUM, RAD_TX_GPIO, RAD_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    ESP_LOGI(TAG, "init: UART%d %d 8N1 tx=%d rx=%d, 5Hz poll",
             RAD_UART_NUM, RAD_BAUD, RAD_TX_GPIO, RAD_RX_GPIO);

    xTaskCreate(radar_task, "radar", 4096, NULL, 5, NULL);
}

bool radar_is_online(void)
{
    return s_online;
}

bool radar_get_target(radar_target_t *out)
{
    if (!out) return false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_target;
    xSemaphoreGive(s_lock);
    return out->valid;
}
