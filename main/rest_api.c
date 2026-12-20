#include "rest_api.h"
#include <esp_heap_caps.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mode_manager.h"
#include "audio_impact.h"
#include "identity.h"
#include "status.h"
#include "servo.h"
#include "doa.h"
#include "display_mode.h"
#include "evlog.h"
#include "radar.h"
#include "fusion.h"
#include "events.h"
#include "zone_tracker.h"
#include "mqtt_publisher.h"
#include "epd_task.h"
#include "epd.h"
#include "epd_pages.h"
#include "epd_calendar.h"
#include <time.h>

static const char *TAG = "rest";
static httpd_handle_t s_server = NULL;

/* Device ID from NVS (generated on first boot, persistent).
 * Defined in main.c, declared extern here. */
extern char g_device_id[8];

/* Rate limiter for /api/point and /api/shake (shared, min 500ms). */
#define POINT_MIN_INTERVAL_US  500000
static int64_t s_last_point_us = 0;

/* Shake-in-progress flag: blocks /api/point and /api/mode during shake. */
static volatile bool s_shaking = false;

/* Clock-direction → servo angle mapping. 2oc and 10oc are clamped to
 * the ±100° mechanical limit. */
static const struct {
    const char *name;
    float angle;
} s_dir_map[] = {
    {"2oc",  -100.0f},
    {"3oc",   -90.0f},
    {"4oc",   -60.0f},
    {"5oc",   -30.0f},
    {"6oc",     0.0f},
    {"7oc",    30.0f},
    {"8oc",    60.0f},
    {"9oc",    90.0f},
    {"10oc",  100.0f},
};
#define N_DIR  (sizeof(s_dir_map) / sizeof(s_dir_map[0]))

#define MAX_BODY_LEN 128
/* 74-M1:/api/display 载荷上限与 display_mode 一致(medgrid 7 天 ~1KB)。 */
#define DISPLAY_BODY_LEN (DISPLAY_PAYLOAD_MAX + 1)

/* ---- CORS + error helpers ---- */
static void set_cors(httpd_req_t *req)
{
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");
}

static esp_err_t send_json_ok(httpd_req_t *req, const char *body)
{
    set_cors(req);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, body);
    return ESP_OK;
}

static esp_err_t send_error(httpd_req_t *req, int code, const char *error, const char *message)
{
    set_cors(req);
    httpd_resp_set_type(req, "application/json");
    const char *status = code == 401 ? "401 Unauthorized" :
                         code == 400 ? "400 Bad Request" :
                         code == 403 ? "403 Forbidden" :
                         code == 429 ? "429 Too Many Requests" :
                                       "500 Internal Server Error";
    httpd_resp_set_status(req, status);
    char body[200];
    snprintf(body, sizeof(body), "{\"ok\":false,\"error\":\"%s\",\"message\":\"%s\"}",
             error, message);
    httpd_resp_sendstr(req, body);
    return ESP_OK;
}

static bool check_auth(httpd_req_t *req)
{
    char query[128];
    char dev_id[16] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "device_id", dev_id, sizeof(dev_id)) == ESP_OK &&
        strcmp(dev_id, g_device_id) == 0) {
        return true;
    }
    send_error(req, 401, "unauthorized", "invalid or missing device_id");
    return false;
}

/* Read POST body into buf (null-terminated). Returns true on success. */
static bool read_body(httpd_req_t *req, char *buf, size_t bufsize)
{
    int len = req->content_len;
    if (len <= 0) {
        send_error(req, 400, "bad_request", "empty body");
        return false;
    }
    if (len >= (int)bufsize) {
        send_error(req, 400, "bad_request", "body too long");
        return false;
    }
    int ret = httpd_req_recv(req, buf, bufsize - 1);
    if (ret <= 0) {
        send_error(req, 400, "bad_request", "failed to read body");
        return false;
    }
    buf[ret] = '\0';
    return true;
}

/* Extract string value for key from JSON-like body.
 * Body format: {"key":"value"} or {"key":123}
 * Returns true if found and copies value (null-terminated). */
static bool json_get_str(const char *body, const char *key, char *out, size_t outsize)
{
    char pattern[32];
    snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    const char *p = strstr(body, pattern);
    if (!p) return false;
    p += strlen(pattern);
    /* skip : and whitespace */
    while (*p && (*p == ':' || *p == ' ' || *p == '\t')) p++;
    if (*p == '"') {
        p++;
        size_t i = 0;
        while (*p && *p != '"' && i < outsize - 1) out[i++] = *p++;
        out[i] = '\0';
    } else {
        size_t i = 0;
        while (*p && *p != ',' && *p != '}' && *p != ' ' && i < outsize - 1)
            out[i++] = *p++;
        out[i] = '\0';
    }
    return true;
}

bool json_get_int(const char *body, const char *key, int *out)   /* 97: radar_turn 复用 */
{
    char buf[16];
    if (!json_get_str(body, key, buf, sizeof(buf))) return false;
    *out = atoi(buf);
    return true;
}

/* ---- Handlers ---- */

/* GET /api/ping — no auth, heartbeat only. */
static esp_err_t handler_ping(httpd_req_t *req)
{
    return send_json_ok(req, "{\"ok\":true}");
}

/* 74-M1 显示框架:POST /api/display?device_id=X(docs/74 §4 同构载荷)。
 * {"mode":"weather|todo|status|medgrid|msg|calendar|calendar_overlay",
 *  "ttl_sec":90, ...mode 专属字段} — 与 MQTT cmd/display 完全同构,
 *  汇聚到 display_mode_show。 */
static esp_err_t handler_display_post(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;

    static char body[DISPLAY_BODY_LEN];   /* 静态:1KB 栈太重 */
    if (!read_body(req, body, sizeof(body))) return ESP_OK;

    char mode_str[24] = {0};
    if (!json_get_str(body, "mode", mode_str, sizeof(mode_str))) {
        return send_error(req, 400, "bad_request", "missing 'mode'");
    }
    int mode = display_mode_from_name(mode_str);
    if (mode < 0) {
        return send_error(req, 400, "bad_mode", "unknown display mode");
    }
    int ttl = 0;
    json_get_int(body, "ttl_sec", &ttl);

    if (!display_mode_show(mode, body, ttl)) {
        return send_error(req, 500, "show_failed", "display_mode_show");
    }
    char resp[128];
    int64_t remain = display_mode_ttl_remaining_ms();
    snprintf(resp, sizeof(resp),
             "{\"ok\":true,\"mode\":\"%s\",\"ttl_remaining_sec\":%ld,\"seq\":%lu}",
             display_mode_name(mode),
             remain < 0 ? -1L : (long)(remain / 1000),
             (unsigned long)display_mode_seq());
    return send_json_ok(req, resp);
}

/* GET /api/display — 当前生效模式(调试/对账)。 */
static esp_err_t handler_display_get(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char resp[128];
    int64_t remain = display_mode_ttl_remaining_ms();
    snprintf(resp, sizeof(resp),
             "{\"ok\":true,\"mode\":\"%s\",\"ttl_remaining_sec\":%ld,\"seq\":%lu}",
             display_mode_name(display_mode_active()),
             remain < 0 ? -1L : (long)(remain / 1000),
             (unsigned long)display_mode_seq());
    return send_json_ok(req, resp);
}

/* P-A (docs/73 §4.3): 本 boot 的复位原因 — 掉线=整机重启后, curl
 * /api/status 即可读出 BROWNOUT/PANIC/WDT, 无需串口。evlog 的 EV_BOOT
 * 会被 32 槽环形刷掉, 此字段常驻。 */
static const char *rst_reason_name(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXT";
    case ESP_RST_SW:        return "SW";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "WDT";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    case ESP_RST_USB:       return "USB";
    case ESP_RST_JTAG:      return "JTAG";
    default:                return "OTHER";
    }
}

/* OPTIONS catch-all for CORS preflight. */
static esp_err_t handler_options(httpd_req_t *req)
{
    set_cors(req);
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
}

/* GET /api/status?device_id=XXXX */
static esp_err_t handler_status(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;

    device_status_t st;
    status_get(&st);

    const char *sect_label = doa_sextant_label(st.stable_sect, DOA_MODE_3MIC);
    if (!sect_label) sect_label = "--";

    /* Phase 4 (US-007): radar / fusion / sub-mode snapshot fields,
     * read directly from the owning modules at request time. */
    radar_target_t rt;
    bool rt_valid = radar_get_target(&rt);
    bool rt_online = radar_is_online();
    fusion_result_t fr;
    fusion_get_last(&fr);
    static const char *subnames[] = {"audio_only", "fusion", "radar_follow"};
    static const char *oornames[] = {"hold", "clamp", "home", "scan"};
    /* radar_tgt_state_t values are bit masks, not sequential — map by switch. */
    const char *rt_state;
    switch (rt.state) {
    case RADAR_TGT_APPROACH: rt_state = "approach"; break;
    case RADAR_TGT_DEPART:   rt_state = "depart";   break;
    case RADAR_TGT_MOTION:   rt_state = "motion";   break;
    case RADAR_TGT_BREATH:   rt_state = "breath";   break;
    default:                 rt_state = "none";     break;
    }

    /* 12-20: 时间字段——NTP 是否同步此前只能靠日历日期猜(编译日期回落会
     * 混淆)，这里直接暴露墙钟与 epoch；time_synced 与月历同一判据。 */
    time_t now = time(NULL);
    struct tm tm_now;
    localtime_r(&now, &tm_now);

    char body[900];
    snprintf(body, sizeof(body),
        "{\"ok\":true,"
        "\"mode\":\"%s\","
        "\"submode\":\"%s\","
        "\"oor\":\"%s\","
        "\"still_min\":%u,"
        "\"assoc_gate\":%s,"
        "\"mount_height_cm\":%u,"
        "\"servo\":%.1f,"
        "\"moving\":%s,"
        "\"azimuth\":%.0f,"
        "\"sect\":\"%s\","
        "\"conf\":%.2f,"
        "\"radar\":{\"online\":%s,\"fall_detect\":%s,\"fall_state\":\"%s\",\"spread_mm\":%d,"
        "\"target\":{\"valid\":%s,\"state\":\"%s\","
        "\"range_mm\":%u,\"azimuth\":%.0f,\"rb_conf\":%u,\"ang_conf\":%u,"
        "\"frame_idx\":%lu}},"
        "\"fusion\":{\"evaluated\":%s,\"associated\":%s,\"doa_az\":%.0f,"
        "\"radar_az\":%.0f,\"diff\":%.0f,\"range_mm\":%u},"
        "\"mqtt\":{\"connected\":%s,\"seq\":%lu,\"dropped\":%lu,\"in_zone\":%s},"
        "\"wifi\":\"%s\","
        "\"ip\":\"%s\","
        "\"host\":\"%s\","
        "\"rst\":%d,"
        "\"rst_reason\":\"%s\","
        "\"time\":\"%04d-%02d-%02d %02d:%02d:%02d\","
        "\"epoch\":%lld,"
        "\"time_synced\":%s"
        "}",
        st.mode == MODE_COMMAND ? "command" : "track",
        subnames[mode_manager_get_submode()],
        oornames[mode_manager_get_oor_policy()],
        (unsigned)mode_manager_get_still_min(),
        mode_manager_get_assoc_gate() ? "true" : "false",
        (unsigned)mode_manager_get_mount_height_cm(),
        st.servo_angle,
        st.servo_moving ? "true" : "false",
        st.azimuth,
        sect_label,
        st.confidence,
        rt_online ? "true" : "false",
        mode_manager_get_fall_detect() ? "true" : "false",
        radar_get_fall_state() == RADAR_FALL_SUSPECT ? "suspect" :
        radar_get_fall_state() == RADAR_FALL_PENDING ? "pending" : "idle",
        radar_get_spread_mm(),
        rt_valid ? "true" : "false",
        rt_valid ? rt_state : "none",
        rt_valid ? rt.range_mm : 0,
        rt_valid ? rt.azimuth_deg : 0.0f,
        rt_valid ? rt.rb_conf : 0,
        rt_valid ? rt.angle_conf : 0,
        (unsigned long)(rt_valid ? rt.frame_idx : 0),
        fr.evaluated ? "true" : "false",
        fr.associated ? "true" : "false",
        fr.doa_az_deg, fr.radar_az_deg, fr.angle_diff_deg,
        fr.range_mm,
        mqtt_publisher_is_connected() ? "true" : "false",
        (unsigned long)mqtt_publisher_seq(),
        (unsigned long)mqtt_publisher_dropped(),
        zone_in() ? "true" : "false",
        st.wifi_connected ? "connected" : "disconnected",
        st.ip[0] ? st.ip : "",
        st.hostname[0] ? st.hostname : "",
        (int)esp_reset_reason(),
        rst_reason_name(esp_reset_reason()),
        tm_now.tm_year + 1900, tm_now.tm_mon + 1, tm_now.tm_mday,
        tm_now.tm_hour, tm_now.tm_min, tm_now.tm_sec,
        (long long)now,
        epd_calendar_time_ready() ? "true" : "false");

    return send_json_ok(req, body);
}

/* Embedded visualization page (main/index.html via EMBED_FILES). Served
 * without auth — the page itself carries no data; every /api endpoint
 * still requires device_id. */
extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[]   asm("_binary_index_html_end");

static esp_err_t handler_root(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    /* 11-27：内嵌页无版本号，Safari 激进缓存旧版（狂徒平滑代码不出现
     * 实录）——禁缓存，每次拉最新（页面 ~30KB，局域网无压力）。 */
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, must-revalidate");
    httpd_resp_set_hdr(req, "Pragma", "no-cache");
    httpd_resp_set_hdr(req, "Expires", "0");
    return httpd_resp_send(req, (const char *)index_html_start,
                           index_html_end - index_html_start);
}

/* GET /api/events?device_id=XXXX[&since=SEQ]
 * Returns the newest 32 scene events; pass since=<last seq seen> for
 * incremental polling. Events older than the ring window are skipped. */
static esp_err_t handler_events(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;

    uint32_t since = 0;
    char query[128], val[12];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "since", val, sizeof(val)) == ESP_OK) {
        since = (uint32_t)strtoul(val, NULL, 10);
    }

    app_event_t evs[32];
    uint32_t next = 0;
    int n = events_get(evs, 32, since, &next);

    char *body = malloc(256 + (size_t)n * 80);
    if (!body) {
        return send_error(req, 500, "oom", "cannot allocate response buffer");
    }
    int pos = snprintf(body, 256, "{\"ok\":true,\"next\":%lu,\"events\":[",
                       (unsigned long)next);
    for (int i = 0; i < n && pos > 0; i++) {
        pos += snprintf(body + pos, 80,
            "%s{\"seq\":%lu,\"ms\":%lu,\"type\":\"%s\",\"v1\":%d,\"v2\":%d}",
            i ? "," : "",
            (unsigned long)evs[i].seq,
            (unsigned long)evs[i].uptime_ms,
            events_type_name(evs[i].type),
            evs[i].v1, evs[i].v2);
    }
    if (pos > 0 && pos < 256 + n * 80) {
        snprintf(body + pos, 16, "]}");
    } else {
        free(body);
        return send_error(req, 500, "oom", "response overflow");
    }
    esp_err_t r = send_json_ok(req, body);
    free(body);
    return r;
}

/* GET /api/logs?device_id=XXXX
 * Returns last 32 evlog events as compact JSON. Heap-allocates the response
 * (up to ~3 KB); caller (httpd task) frees on completion. */
static esp_err_t handler_logs(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;

    int cap = evlog_capacity();
    event_t *events = malloc((size_t)cap * sizeof(event_t));
    if (!events) {
        return send_error(req, 500, "oom", "cannot allocate events buffer");
    }
    int n = evlog_get_events(events, cap);
    uint32_t boot = evlog_get_boot_count();

    /* Worst case: 32 events × ~85 bytes + envelope ≈ 2.8 KB */
    char *body = malloc(3200);
    if (!body) {
        free(events);
        return send_error(req, 500, "oom", "cannot allocate response buffer");
    }

    int pos = snprintf(body, 3200,
        "{\"ok\":true,\"boot\":%lu,\"events\":[",
        (unsigned long)boot);

    for (int i = 0; i < n && pos < 3000; i++) {
        const char *tstr = evlog_type_str(events[i].type);
        const char *fstr = evlog_flags_str(events[i].type, events[i].flags);
        pos += snprintf(body + pos, (size_t)(3200 - pos),
            "%s{\"seq\":%u,\"ms\":%lu,\"type\":\"%s\"",
            (i > 0 ? "," : ""),
            events[i].seq,
            (unsigned long)events[i].uptime_ms,
            tstr);
        if (fstr) {
            pos += snprintf(body + pos, (size_t)(3200 - pos),
                ",\"flags\":\"%s\"", fstr);
        }
        pos += snprintf(body + pos, (size_t)(3200 - pos),
            ",\"value\":%d}", events[i].value);
    }

    pos += snprintf(body + pos, (size_t)(3200 - pos), "]}");
    (void)pos;

    free(events);
    esp_err_t r = send_json_ok(req, body);
    free(body);
    return r;
}

/* POST /api/mode?device_id=XXXX
 * Body: {"mode":"command"} or {"mode":"track"}
 * Optional: {"mode":"command","timeout":0}  (0 = no auto-return)
 * Optional (Phase 3, US-005/US-006): "submode":"audio_only|fusion|radar_follow"
 * and/or "oor":"hold|clamp|home|scan". At least one of mode/submode/oor
 * must be present; fields are applied independently.
 */
static esp_err_t handler_mode(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;

    /* Reject mode switch during shake. */
    if (s_shaking) {
        return send_error(req, 409, "shaking",
                          "shake in progress, wait for completion");
    }

    char body[MAX_BODY_LEN];
    if (!read_body(req, body, sizeof(body))) return ESP_OK;

    char mode_str[16] = {0};
    char sub_str[16] = {0};
    char oor_str[8] = {0};
    bool has_mode = json_get_str(body, "mode", mode_str, sizeof(mode_str));
    bool has_sub  = json_get_str(body, "submode", sub_str, sizeof(sub_str));
    bool has_oor  = json_get_str(body, "oor", oor_str, sizeof(oor_str));
    int still_probe = -1;
    bool has_still = json_get_int(body, "still_min", &still_probe);
    int gate_probe = -1;
    bool has_gate = json_get_int(body, "assoc_gate", &gate_probe);

    int fall_probe = -1;
    bool has_fall = json_get_int(body, "fall_detect", &fall_probe);
    if (!has_mode && !has_sub && !has_oor && !has_still && !has_gate && !has_fall) {
        return send_error(req, 400, "bad_request",
                          "need at least one of 'mode'/'submode'/'oor'/'still_min'/'assoc_gate'/'fall_detect'");
    }

    if (has_mode) {
        if (strcmp(mode_str, "command") == 0) {
            int timeout = -1;  /* -1 = use default */
            json_get_int(body, "timeout", &timeout);
            /* 97a M-2：人工入口置 MANUAL（覆盖 SESSION 残留）——所有自动
             * 路径（radar/start/resume）见 MANUAL 即不动，直到 track 清除 */
            mode_manager_set_oneshot_src(ONESHOT_MANUAL);
            mode_manager_set(MODE_COMMAND, timeout);
        } else if (strcmp(mode_str, "track") == 0) {
            mode_manager_set_oneshot_src(ONESHOT_NONE);   /* 清人工锁定 */
            mode_manager_set(MODE_TRACK, 0);
        } else {
            return send_error(req, 400, "bad_request",
                              "mode must be 'track' or 'command'");
        }
    }

    if (has_sub) {
        if (strcmp(sub_str, "audio_only") == 0) {
            mode_manager_set_submode(TRACK_AUDIO_ONLY);
        } else if (strcmp(sub_str, "fusion") == 0) {
            mode_manager_set_submode(TRACK_FUSION);
        } else if (strcmp(sub_str, "radar_follow") == 0) {
            mode_manager_set_submode(TRACK_RADAR_FOLLOW);
        } else {
            return send_error(req, 400, "bad_request",
                              "submode must be audio_only|fusion|radar_follow");
        }
    }

    if (has_oor) {
        if (strcmp(oor_str, "hold") == 0) {
            mode_manager_set_oor_policy(OOR_HOLD);
        } else if (strcmp(oor_str, "clamp") == 0) {
            mode_manager_set_oor_policy(OOR_CLAMP);
        } else if (strcmp(oor_str, "home") == 0) {
            mode_manager_set_oor_policy(OOR_HOME);
        } else if (strcmp(oor_str, "scan") == 0) {
            mode_manager_set_oor_policy(OOR_SCAN);
        } else {
            return send_error(req, 400, "bad_request",
                              "oor must be hold|clamp|home|scan");
        }
    }

    int still_min = -1;   /* -1 = field absent */
    json_get_int(body, "still_min", &still_min);
    if (still_min > 1440) {
        return send_error(req, 400, "bad_request", "still_min must be 0..1440");
    }
    if (still_min >= 0) {
        mode_manager_set_still_min((uint16_t)still_min);
    }

    int gate = -1;
    json_get_int(body, "assoc_gate", &gate);
    if (gate > 1) {
        return send_error(req, 400, "bad_request", "assoc_gate must be 0 or 1");
    }
    if (gate >= 0) {
        mode_manager_set_assoc_gate(gate != 0);
    }

    int fall = -1;
    json_get_int(body, "fall_detect", &fall);
    if (fall > 1) {
        return send_error(req, 400, "bad_request", "fall_detect must be 0 or 1");
    }
    if (fall >= 0) {
        mode_manager_set_fall_detect(fall != 0);
    }

    static const char *subnames[] = {"audio_only", "fusion", "radar_follow"};
    static const char *oornames[] = {"hold", "clamp", "home", "scan"};
    char resp[168];
    snprintf(resp, sizeof(resp),
             "{\"ok\":true,\"mode\":\"%s\",\"submode\":\"%s\",\"oor\":\"%s\","
             "\"still_min\":%u,\"assoc_gate\":%s,\"fall_detect\":%s}",
             mode_manager_get() == MODE_COMMAND ? "command" : "track",
             subnames[mode_manager_get_submode()],
             oornames[mode_manager_get_oor_policy()],
             (unsigned)mode_manager_get_still_min(),
             mode_manager_get_assoc_gate() ? "true" : "false",
             mode_manager_get_fall_detect() ? "true" : "false");
    return send_json_ok(req, resp);
}

/* GET /api/radar?device_id=XXXX — radar config readback (US-010):
 * factory bounds + user config + sensing state, queried on demand. */
static esp_err_t handler_radar_get(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;

    radar_cfg_t c;
    if (!radar_req_get_cfg(&c, 3000)) {
        return send_error(req, 503, "radar_busy",
                          "radar busy/offline, try again");
    }
    const zone_cfg_t *z = zone_cfg();
    char body[560];
    snprintf(body, sizeof(body),
        "{\"ok\":true,\"online\":%s,\"sensing\":%s,"
        "\"bounds\":{\"mot\":[%u,%u],\"micro\":[%u,%u],\"bhr\":[%u,%u]},"
        "\"cfg\":{\"mot\":[%u,%u],\"mot_lvl\":%u,"
        "\"micro\":[%u,%u],\"micro_lvl\":%u,"
        "\"bhr\":[%u,%u],\"bhr_lvl\":%u},"
        "\"zone\":{\"enter_mm\":%u,\"debounce\":%u,\"hyst_mm\":%u,"
        "\"leave\":%u,\"lost_ms\":%u}}",
        c.online ? "true" : "false",
        c.sensing ? "true" : "false",
        c.b_mot_min, c.b_mot_max, c.b_micro_min, c.b_micro_max,
        c.b_bhr_min, c.b_bhr_max,
        c.mot_min, c.mot_max, c.mot_lvl,
        c.micro_min, c.micro_max, c.micro_lvl,
        c.bhr_min, c.bhr_max, c.bhr_lvl,
        z->enter_mm, z->debounce, z->hyst_mm, z->leave, z->lost_ms);
    return send_json_ok(req, body);
}

/* POST /api/radar?device_id=XXXX — apply config fields (all optional,
 * cm units, levels 0-10) and optionally save to the radar's flash.
 * Body: {"sensing":1,"mot_min":50,"mot_max":1000,"mot_lvl":5,
 *        "bhr_min":80,"bhr_max":255,"bhr_lvl":3,"save":1}
 * docs/48 zone params (ESP-side, NVS "zcfg", mm units) are also accepted
 * here: {"zone_enter_mm":1500,"zone_debounce":3,"zone_hyst_mm":400,
 *        "zone_leave":5,"zone_lost_ms":2000} — they don't touch the radar
 * module, so they work even while it is offline. */
static esp_err_t handler_radar_post(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;

    char body[MAX_BODY_LEN];
    if (!read_body(req, body, sizeof(body))) return ESP_OK;

    /* Zone params first — pure ESP-side, never needs the radar mailbox. */
    zone_cfg_t z = *zone_cfg();
    bool zone_touched = false;
    int tmp;   /* reused by the radar-module fields below */
    if (json_get_int(body, "zone_enter_mm", &tmp)) {
        z.enter_mm = (uint16_t)tmp; zone_touched = true;
    }
    if (json_get_int(body, "zone_debounce", &tmp)) {
        z.debounce = (uint16_t)tmp; zone_touched = true;
    }
    if (json_get_int(body, "zone_hyst_mm", &tmp)) {
        z.hyst_mm = (uint16_t)tmp; zone_touched = true;
    }
    if (json_get_int(body, "zone_leave", &tmp)) {
        z.leave = (uint16_t)tmp; zone_touched = true;
    }
    if (json_get_int(body, "zone_lost_ms", &tmp)) {
        z.lost_ms = (uint16_t)tmp; zone_touched = true;
    }
    if (zone_touched && !zone_cfg_set(&z)) {
        return send_error(req, 400, "bad_request",
                          "zone param out of range (enter 300-6000, "
                          "debounce 1-10, hyst 50-2000, leave 1-20, "
                          "lost 200-10000)");
    }

    radar_set_req_t r = {0};
    if (json_get_int(body, "sensing", &tmp)) {
        r.mask |= RAD_SET_SENSING;
        r.sensing = tmp != 0;
    }
    if (json_get_int(body, "mot_min", &tmp)) {
        if (tmp < 0 || tmp > 1400) return send_error(req, 400, "bad_request", "mot_min 0-1400 cm");
        r.mask |= RAD_SET_MOT_MIN; r.mot_min = (uint16_t)tmp;
    }
    if (json_get_int(body, "mot_max", &tmp)) {
        if (tmp < 0 || tmp > 1400) return send_error(req, 400, "bad_request", "mot_max 0-1400 cm");
        r.mask |= RAD_SET_MOT_MAX; r.mot_max = (uint16_t)tmp;
    }
    if (json_get_int(body, "bhr_min", &tmp)) {
        if (tmp < 0 || tmp > 650) return send_error(req, 400, "bad_request", "bhr_min 0-650 cm");
        r.mask |= RAD_SET_BHR_MIN; r.bhr_min = (uint16_t)tmp;
    }
    if (json_get_int(body, "bhr_max", &tmp)) {
        if (tmp < 0 || tmp > 650) return send_error(req, 400, "bad_request", "bhr_max 0-650 cm");
        r.mask |= RAD_SET_BHR_MAX; r.bhr_max = (uint16_t)tmp;
    }
    if (json_get_int(body, "mot_lvl", &tmp)) {
        if (tmp < 0 || tmp > 10) return send_error(req, 400, "bad_request", "mot_lvl 0-10");
        r.mask |= RAD_SET_MOT_LVL; r.mot_lvl = (uint16_t)tmp;
    }
    if (json_get_int(body, "bhr_lvl", &tmp)) {
        if (tmp < 0 || tmp > 10) return send_error(req, 400, "bad_request", "bhr_lvl 0-10");
        r.mask |= RAD_SET_BHR_LVL; r.bhr_lvl = (uint16_t)tmp;
    }
    if (json_get_int(body, "save", &tmp) && tmp) r.mask |= RAD_SET_SAVE;

    if (!r.mask) {
        if (zone_touched) {
            /* Zone-only request — nothing to forward to the radar. */
            const zone_cfg_t *zc = zone_cfg();
            char zo[240];
            snprintf(zo, sizeof(zo),
                "{\"ok\":true,\"zone\":{\"enter_mm\":%u,\"debounce\":%u,"
                "\"hyst_mm\":%u,\"leave\":%u,\"lost_ms\":%u}}",
                zc->enter_mm, zc->debounce, zc->hyst_mm, zc->leave,
                zc->lost_ms);
            return send_json_ok(req, zo);
        }
        return send_error(req, 400, "bad_request",
                          "no valid fields (sensing/mot_min/mot_max/mot_lvl/bhr_min/bhr_max/bhr_lvl/save or zone_*)");
    }

    radar_cfg_t c;
    if (!radar_req_set_cfg(&r, &c, 8000)) {
        return send_error(req, 503, "radar_busy", "radar busy/offline, try again");
    }

    /* per-field verification against readback */
    bool v_ok = true;
    if ((r.mask & RAD_SET_MOT_MIN) && c.mot_min != r.mot_min) v_ok = false;
    if ((r.mask & RAD_SET_MOT_MAX) && c.mot_max != r.mot_max) v_ok = false;
    if ((r.mask & RAD_SET_BHR_MIN) && c.bhr_min != r.bhr_min) v_ok = false;
    if ((r.mask & RAD_SET_BHR_MAX) && c.bhr_max != r.bhr_max) v_ok = false;
    if ((r.mask & RAD_SET_SENSING) && c.sensing != r.sensing) v_ok = false;

    char out[560];
    const zone_cfg_t *zc = zone_cfg();
    snprintf(out, sizeof(out),
        "{\"ok\":true,\"verified\":%s,"
        "\"cfg\":{\"mot\":[%u,%u],\"mot_lvl\":%u,\"bhr\":[%u,%u],\"bhr_lvl\":%u,"
        "\"sensing\":%s},"
        "\"zone\":{\"enter_mm\":%u,\"debounce\":%u,\"hyst_mm\":%u,"
        "\"leave\":%u,\"lost_ms\":%u}}",
        v_ok ? "true" : "false (readback differs — some settings are "
                       "ineffective in this firmware)",
        c.mot_min, c.mot_max, c.mot_lvl, c.bhr_min, c.bhr_max, c.bhr_lvl,
        c.sensing ? "true" : "false",
        zc->enter_mm, zc->debounce, zc->hyst_mm, zc->leave, zc->lost_ms);
    return send_json_ok(req, out);
}

/* POST /api/radar/reset?device_id=XXXX — radar system reset. Also the
 * operator's "clear phantom target" button. The radar re-inits for ~5 s;
 * polling resumes automatically. */
static esp_err_t handler_radar_reset(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    if (!radar_req_reset(1000)) {
        return send_error(req, 503, "radar_busy", "radar busy, try again");
    }
    return send_json_ok(req,
        "{\"ok\":true,\"restarting\":true,\"eta_s\":5,"
         "\"note\":\"re-applies sensing-on + distance gates\"}");
}

/* POST /api/epd/test?device_id=XXXX — re-run e-ink init + clear + tri-color
 * test pattern (~30 s) on the parked EPD task. Bench bring-up helper: no
 * reboot needed to see the EPD serial diagnostics. */

/* GET /api/memtest?device_id=XXXX&bytes=38880 — PSRAM/integrity probe:
 * write a known pattern to a >MALLOC_ALWAYSINTERNAL block (i.e. PSRAM when
 * SPIRAM_USE_MALLOC is on), read it back, count mismatches. 2026-11-17
 * MENGOR 5.83 花屏 hunt: host-replica render is clean, so the corruption
 * lives in the device-side buffer path (suspect: CPU<->PSRAM). */
static esp_err_t handler_memtest(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    int nbytes = 38880;
    char q[64] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        char v[12] = {0};
        if (httpd_query_key_value(q, "bytes", v, sizeof(v)) == ESP_OK)
            nbytes = atoi(v);
        if (nbytes < 4096) nbytes = 4096;
        if (nbytes > 256 * 1024) nbytes = 256 * 1024;
    }

    uint8_t *buf = malloc(nbytes);
    if (!buf)
        return send_error(req, 500, "oom", "memtest malloc");
    bool in_psram = esp_ptr_external_ram(buf);

    uint32_t errors = 0;
    int first_bad = -1;
    uint8_t first_got = 0, first_want = 0;
    /* pass 1: position-derived pattern */
    for (int i = 0; i < nbytes; i++)
        buf[i] = (uint8_t)((i * 7 + (i >> 8)) & 0xFF);
    for (int i = 0; i < nbytes; i++) {
        uint8_t want = (uint8_t)((i * 7 + (i >> 8)) & 0xFF);
        if (buf[i] != want) {
            errors++;
            if (first_bad < 0) { first_bad = i; first_got = buf[i]; first_want = want; }
        }
    }
    /* pass 2: 0xFF/0x00 */
    uint32_t errors2 = 0;
    memset(buf, 0xFF, nbytes);
    for (int i = 0; i < nbytes; i++) if (buf[i] != 0xFF) errors2++;
    memset(buf, 0x00, nbytes);
    for (int i = 0; i < nbytes; i++) if (buf[i] != 0x00) errors2++;
    free(buf);

    char out[256];
    snprintf(out, sizeof(out),
             "{\"ok\":true,\"bytes\":%d,\"psram\":%s,"
             "\"pattern_errors\":%lu,\"ff00_errors\":%lu,"
             "\"first_bad\":%d,\"got\":%u,\"want\":%u}",
             nbytes, in_psram ? "true" : "false",
             (unsigned long)errors, (unsigned long)errors2,
             first_bad, first_got, first_want);
    return send_json_ok(req, out);
}

/* POST /api/epd/plane?device_id=X&w=1|r=1 — plane-selective test pattern:
 * renders draw_test_pattern and sends BW-only / RED-only / both.
 * 5.83 only（运行时门控，R26-A2 单 bin）。 */
static esp_err_t handler_epd_plane(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    if (!epd_panel_is_583()) {
        return send_error(req, 404, "panel_unsupported",
                          "plane isolation is a 5.83 bench feature");
    }
    int which = 0;
    char q[64] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        char v[4] = {0};
        if (httpd_query_key_value(q, "w", v, sizeof(v)) == ESP_OK && v[0] == '1')
            which = 1;
        if (httpd_query_key_value(q, "r", v, sizeof(v)) == ESP_OK && v[0] == '1')
            which = 2;
    }
    epd_task_plane_test(which);
    char jb[80];
    snprintf(jb, sizeof(jb), "{\"ok\":true,\"which\":%d,\"eta_s\":30}", which);
    return send_json_ok(req, jb);
}

static esp_err_t handler_epd_test(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    epd_task_test_trigger();
    return send_json_ok(req,
        "{\"ok\":true,\"triggered\":true,\"eta_s\":30,"
        "\"note\":\"init+clear+test-pattern; watch EPD lines on serial\"}");
}

/* POST /api/epd/wiring?device_id=XXXX — panel wiring self-check (~2 s).
 * Uses BUSY as the panel's feedback: RES pulse proves power+RES+BUSY,
 * SW-reset command proves the SPI chain (SCK/SDO/CS/DC). */
static esp_err_t handler_epd_wiring(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    epd_wiring_t w;
    bool ok = epd_wiring_check(&w);
    const char *verdict;
    if (!w.busy_pullup)
        verdict = "BUSY actively held LOW by the panel (wedged) — power-cycle "
                  "the panel itself (reseat the 24-pin FPC) or replace it";
    else if (w.busy_flips > 5)
        verdict = "BUSY floating: BUSY wire broken or adapter unpowered";
    else if (!w.reset_reaction)
        verdict = "no reaction to reset: check VCI/GND power + RES + BUSY wires";
    else if (!w.cmd_reaction)
        verdict = "power/RES/BUSY ok; SPI chain broken: check SCK/SDA/CS/DC";
    else
        verdict = "wiring OK";
    char buf[288];
    snprintf(buf, sizeof(buf),
        "{\"ok\":%s,\"busy_pullup\":%d,\"busy_flips\":%d,\"busy_idle\":%d,"
        "\"reset_reaction\":%s,\"cmd_reaction\":%s,\"verdict\":\"%s\"}",
        ok ? "true" : "false", w.busy_pullup, w.busy_flips, w.busy_idle_level,
        w.reset_reaction ? "true" : "false", w.cmd_reaction ? "true" : "false",
        verdict);
    return send_json_ok(req, buf);
}

/* POST /api/epd/recover?device_id=XXXX — hard panel reset (100 ms RES low)
 * for a stuck-busy panel; returns the BUSY level after recovery. */
static esp_err_t handler_epd_recover(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    int busy = epd_deep_recovery();
    char buf[160];
    snprintf(buf, sizeof(buf),
        "{\"ok\":true,\"busy_after\":%d,\"note\":\"%s\"}", busy,
        busy ? "panel idle again — follow with /api/epd/test"
             : "still low — panel needs a real VCI power cycle");
    return send_json_ok(req, buf);
}

/* POST /api/epd/sweep?device_id=XXXX — wire-matrix sweep: pulse each EPD
 * signal GPIO low and watch the others. A live panel answers a RES pulse
 * with a BUSY drop; the reaction matrix reveals the true wiring. */
static esp_err_t handler_epd_sweep(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    int reacts[7];
    int best = epd_wire_sweep(reacts);
    const int *pins = epd_pin_list();
    static const char *names[7] =
        { "SCK", "SDO", "DC", "BUSY", "CS", "RES", "BS" };
    char buf[288];
    int pos = snprintf(buf, sizeof(buf), "{\"ok\":true,\"reactions\":[");
    for (int i = 0; i < 7 && pos < 240; i++) {
        pos += snprintf(buf + pos, sizeof(buf) - pos, "%s{\"%s\":%d,\"lows\":%d}",
                        i ? "," : "", names[i], pins[i], reacts[i]);
    }
    snprintf(buf + pos, sizeof(buf) - pos,
             "],\"best_watch\":\"%s\"}",
             best >= 0 ? names[best] : "none — panel silent on all pins");
    return send_json_ok(req, buf);
}

/* GET /api/epd/status?device_id=XXXX — snapshot of the last/ongoing e-ink
 * selftest run (visibility without serial console / evlog ring). */
static esp_err_t handler_epd_status(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    const epd_result_t *r = epd_last_result();
    char buf[256];
    snprintf(buf, sizeof(buf),
        "{\"ok\":true,\"run_id\":%lu,\"running\":%s,\"init_ok\":%s,"
        "\"clear_ms\":%d,\"pattern_ms\":%d,\"started_ms\":%ld,"
        "\"hint\":\"short durations (<300ms) = panel did not engage the "
        "refresh (power); init_ok=false = panel did not answer PON\"}",
        (unsigned long)r->run_id, r->running ? "true" : "false",
        r->init_ok ? "true" : "false", r->clear_ms, r->pat_ms,
        (long)r->started_uptime_ms);
    return send_json_ok(req, buf);
}

/* GET /api/epd/frame?device_id=XXXX&step=3 — 帧缓冲 ASCII 转储(调试):
 * 把当前生效 (mode,payload) 纯渲染进影子缓冲(不刷屏),bw/red 平面
 * 降采样成文本('#'=黑 'R'=红 '.'=白)。用于屏上结果 vs 固件所画的
 * 像素级对账(2026-11-05 anan 月历错位排查)。seq 渲染前后各读一次,
 * 变了说明与 EPD task 并发渲染过,重试一次。 */
static esp_err_t handler_epd_frame(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    int step = 3;
    char q[64] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        char v[8] = {0};
        if (httpd_query_key_value(q, "step", v, sizeof(v)) == ESP_OK) {
            step = atoi(v);
            if (step < 1) step = 1;
            if (step > 8) step = 8;
        }
    }

    size_t hdr_cap = 1100;
    size_t w = epd_width() / step, h = epd_height() / step;
    size_t cap = hdr_cap + w * h + h + 16;
    uint8_t *bw = malloc(epd_buf_size());
    uint8_t *red = malloc(epd_buf_size());
    char *out = malloc(cap);
    if (!bw || !red || !out) {
        free(bw); free(red); free(out);
        return send_error(req, 500, "oom", "frame dump buffers");
    }

    int mode = -1;
    char qall[80] = {0};
    /* ?mode=N 覆盖：渲染指定模式（0=纯月历 无 overlay 装饰）——
     * 2026-11-17 花屏二分：隔离 epd_calendar 本体 vs apply_month_decor。 */
    char qmode[8] = {0};
    if (httpd_req_get_url_query_str(req, qall, sizeof(qall)) == ESP_OK &&
        httpd_query_key_value(qall, "mode", qmode, sizeof(qmode)) == ESP_OK) {
        mode = atoi(qmode);
        epd_pages_render(mode, display_mode_payload(), bw, red);
    } else {
    for (int tries = 0; tries < 2; tries++) {
        uint32_t seq0 = display_mode_seq();
        mode = display_mode_active();
        epd_pages_render(mode, display_mode_payload(), bw, red);
        if (display_mode_seq() == seq0) break;
    }
    }

    /* ?blank=1: after render, wipe both planes to white/none — if the dump
     * STILL shows junk, those addresses return stuck values regardless of
     * writes (bad PSRAM region). 2026-11-17 hunt. */
    char qblank[4] = {0};
    if (httpd_req_get_url_query_str(req, qall, sizeof(qall)) == ESP_OK &&
        httpd_query_key_value(qall, "blank", qblank, sizeof(qblank)) == ESP_OK &&
        qblank[0] == '1') {
        memset(bw, 0xFF, epd_buf_size());
        memset(red, 0x00, epd_buf_size());
    }

    /* &hex=red|bw&off=N&len=N — raw plane bytes (fingerprint the junk). */
    char qhex[8] = {0};
    if (httpd_req_get_url_query_str(req, qall, sizeof(qall)) == ESP_OK &&
        httpd_query_key_value(qall, "hex", qhex, sizeof(qhex)) == ESP_OK &&
        (qhex[0] == 'r' || qhex[0] == 'b')) {
        char v[12] = {0};
        int off = 0, len = 256;
        if (httpd_query_key_value(qall, "off", v, sizeof(v)) == ESP_OK) off = atoi(v);
        if (httpd_query_key_value(qall, "len", v, sizeof(v)) == ESP_OK) len = atoi(v);
        if (off < 0) off = 0;
        if (len < 1) len = 1;
        if (off + len > epd_buf_size()) len = epd_buf_size() - off;
        const uint8_t *src = (qhex[0] == 'r') ? red : bw;
        httpd_resp_set_type(req, HTTPD_TYPE_TEXT);
        char lbuf[64];
        for (int i = 0; i < len; i += 16) {
            int n2 = snprintf(lbuf, sizeof(lbuf), "%06x ", off + i);
            for (int j = 0; j < 16 && i + j < len; j++)
                n2 += snprintf(lbuf + n2, sizeof(lbuf) - n2, "%02x ", src[off + i + j]);
            lbuf[n2++] = '\n'; lbuf[n2] = 0;
            httpd_resp_send_chunk(req, lbuf, n2);
        }
        httpd_resp_send_chunk(req, NULL, 0);
        free(bw); free(red); free(out);
        return ESP_OK;
    }

    int n = snprintf(out, hdr_cap, "mode=%s step=%d payload=%.1000s\n",
                     display_mode_name(mode), step,
                     display_mode_payload());
    char *p = out + n;
    for (int y = 0; y + step <= epd_height(); y += step) {
        for (int x = 0; x + step <= epd_width(); x += step) {
            int idx = y * (epd_width() / 8) + x / 8;
            uint8_t bit = 1u << (7 - x % 8);
            *p++ = (red[idx] & bit) ? 'R'
                 : ((bw[idx] & bit) ? '.' : '#');
        }
        *p++ = '\n';
    }
    *p = '\0';

    httpd_resp_set_type(req, HTTPD_TYPE_TEXT);
    esp_err_t e = httpd_resp_send(req, out, p - out);
    free(bw); free(red); free(out);
    return e;
}

/* POST /api/point?device_id=XXXX
 * Body: {"dir":"7oc"} or {"angle":30}
 * Only works in COMMAND mode. Rate-limited to 1 per 500ms.
 */
static esp_err_t handler_point(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;

    /* Reject during shake. */
    if (s_shaking) {
        return send_error(req, 409, "shaking",
                          "shake in progress, wait for completion");
    }

    /* Mode check: /point only in COMMAND mode. */
    if (mode_manager_get() != MODE_COMMAND) {
        return send_error(req, 403, "mode_is_track",
                          "switch to command mode first");
    }

    /* Rate limit. */
    int64_t now = esp_timer_get_time();
    if (now - s_last_point_us < POINT_MIN_INTERVAL_US) {
        return send_error(req, 429, "rate_limited",
                          "min 500ms between commands");
    }

    char body[MAX_BODY_LEN];
    if (!read_body(req, body, sizeof(body))) return ESP_OK;

    /* Parse direction: try "dir" first, then "angle". */
    float target = 0.0f;
    bool  have_target = false;

    char dir_str[8] = {0};
    if (json_get_str(body, "dir", dir_str, sizeof(dir_str))) {
        for (int i = 0; i < (int)N_DIR; i++) {
            if (strcmp(dir_str, s_dir_map[i].name) == 0) {
                target = s_dir_map[i].angle;
                have_target = true;
                break;
            }
        }
        if (!have_target) {
            return send_error(req, 400, "bad_request", "unknown dir value");
        }
    } else if (json_get_str(body, "angle", dir_str, sizeof(dir_str))) {
        target = strtof(dir_str, NULL);
        have_target = true;
    }

    if (!have_target) {
        return send_error(req, 400, "bad_request",
                          "missing 'dir' or 'angle' field");
    }

    /* Clamp to mechanical range, flag if clamped. */
    bool clamped = false;
    if (target > SERVO_ANGLE_MAX_DEG) {
        target = SERVO_ANGLE_MAX_DEG;
        clamped = true;
    }
    if (target < SERVO_ANGLE_MIN_DEG) {
        target = SERVO_ANGLE_MIN_DEG;
        clamped = true;
    }

    /* Command the servo (async — returns immediately). */
    s_last_point_us = now;
    mode_manager_register_command();
    servo_set_angle_deg(target);
    evlog_record(EV_SERVO_CMD, SRC_REST, (int16_t)target);

    ESP_LOGI(TAG, "point: target=%.1f clamped=%d", target, clamped);

    /* Build response. */
    char resp[80];
    snprintf(resp, sizeof(resp),
             "{\"ok\":true,\"servo\":%.1f%s}",
             target, clamped ? ",\"clamped\":true" : "");
    return send_json_ok(req, resp);
}

/* 92 R27 (docs/92 §5.1): MQTT cmd/point 下行入口。与 REST /api/point 的
 * 差别=one-shot 语义（评审 D-7）：TRACK 下收到不拒绝，临时切 COMMAND
 * （resume_sec 后 mode_manager_tick 自动回 TRACK，tracker 驱动随模式
 * 切换自然抑制）；已处 COMMAND 则仅刷新计时。无回执通道，拒绝记
 * EV_CMD_REJECT（shake/限速/参数错），成动记 EV_SERVO_CMD/SRC_MQTT。 */
bool neck_point_mqtt(const char *body, char *reterr, size_t errsz)
{
    if (s_shaking) {
        evlog_record(EV_CMD_REJECT, SRC_MQTT, 1);
        snprintf(reterr, errsz, "shaking");
        return false;
    }

    int64_t now = esp_timer_get_time();
    if (now - s_last_point_us < POINT_MIN_INTERVAL_US) {
        evlog_record(EV_CMD_REJECT, SRC_MQTT, 2);
        snprintf(reterr, errsz, "rate_limited");
        return false;
    }

    float target = 0.0f;
    bool  have_target = false;
    char dir_str[8] = {0};
    if (json_get_str(body, "dir", dir_str, sizeof(dir_str))) {
        for (int i = 0; i < (int)N_DIR; i++) {
            if (strcmp(dir_str, s_dir_map[i].name) == 0) {
                target = s_dir_map[i].angle;
                have_target = true;
                break;
            }
        }
        if (!have_target) {
            evlog_record(EV_CMD_REJECT, SRC_MQTT, 3);
            snprintf(reterr, errsz, "bad_dir");
            return false;
        }
    } else if (json_get_str(body, "angle", dir_str, sizeof(dir_str))) {
        target = strtof(dir_str, NULL);
        have_target = true;
    }
    if (!have_target) {
        evlog_record(EV_CMD_REJECT, SRC_MQTT, 3);
        snprintf(reterr, errsz, "no_target");
        return false;
    }

    if (target > SERVO_ANGLE_MAX_DEG) target = SERVO_ANGLE_MAX_DEG;
    if (target < SERVO_ANGLE_MIN_DEG) target = SERVO_ANGLE_MIN_DEG;

    int resume_sec = 60;
    int tmp = 0;
    if (json_get_int(body, "resume_sec", &tmp)) {
        if (tmp < 5) tmp = 5;
        if (tmp > 3600) tmp = 3600;
        resume_sec = tmp;
    }

    s_last_point_us = now;
    if (mode_manager_get() == MODE_COMMAND) {
        mode_manager_register_command();
    } else {
        mode_manager_set(MODE_COMMAND, resume_sec);
    }
    mode_manager_set_oneshot_src(ONESHOT_MQTT);   /* 96-S1：巡检/语音转向 */
    servo_set_angle_deg(target);
    evlog_record(EV_SERVO_CMD, SRC_MQTT, (int16_t)target);
    ESP_LOGI(TAG, "cmd/point(mqtt): target=%.1f resume=%ds", target, resume_sec);
    if (reterr && errsz) reterr[0] = '\0';
    return true;
}

/* 96-S1 cmd/session：CAM 会话生命周期。
 *   {"state":"start"} → 强制 TRACK/FUSION（3D Mic 接触不良，纯声跟踪不稳，
 *                      雷达+声源融合兜底）；快照会话前子模式供结束还原；
 *                      **不抢占 ONESHOT_MQTT**（巡检拍照窗内被唤醒→等归位）
 *   {"state":"end"}   → 归 0°（6 点）+COMMAND（resume_sec，默认 60）→到期
 *                      自动回 TRACK 并还原子模式
 * 人工 COMMAND（REST /api/mode 或 L1 neck_set_mode，来源=NONE）时 start/end
 * 均不改模式（尊重人工设定），end 仅归位不动模式。 */
bool neck_session_mqtt(const char *body, char *reterr, size_t errsz)
{
    char state[8] = {0};
    if (!json_get_str(body, "state", state, sizeof(state))) {
        snprintf(reterr, errsz, "no_state");
        return false;
    }
    bool is_start = (strcmp(state, "start") == 0);
    audio_impact_set_session(is_start);
    /* resume_sec：缺省 0=永不自动回 TRACK（用户裁决 B 11-26：会话结束
     * 保持指令态直到下次唤醒/人工）；显式给值才自动回（5-3600 钳制）。 */
    int resume_sec = 0;
    int tmp = 0;
    if (json_get_int(body, "resume_sec", &tmp)) {
        if (tmp < 5) tmp = 5;
        if (tmp > 3600) tmp = 3600;
        resume_sec = tmp;
    }
    if (is_start) {
        oneshot_src_t src = mode_manager_oneshot_src();
        if (src == ONESHOT_MQTT) {
            evlog_record(EV_CMD_REJECT, SRC_SESSION, 4);   /* 巡检窗内让路 */
            snprintf(reterr, errsz, "mqtt_oneshot_busy");
            return false;
        }
        if (src == ONESHOT_MANUAL) {
            /* 人工锁定（97a M-2）：不改模式，尊重设定——判定从
             * "COMMAND+NONE" 改为 src==MANUAL（裁决 B 后 NONE 不再代表人工） */
            evlog_record(EV_CMD_REJECT, SRC_SESSION, 5);
            snprintf(reterr, errsz, "manual_command");
            return false;
        }
        /* 顺序要紧（11-26 实录）：先 set TRACK 再 set FUSION——反之
         * mode_manager_set(TRACK) 的 restore_submode 会把刚设的 FUSION
         * 立刻还原成快照（10ms 内 fusion→audio_only）。 */
        mode_manager_snapshot_submode();
        mode_manager_set_oneshot_src(ONESHOT_SESSION);
        mode_manager_set(MODE_TRACK, 0);
        mode_manager_set_submode(TRACK_FUSION);
        evlog_record(EV_MODE_CHG, SRC_SESSION, (int16_t)TRACK_FUSION);
        ESP_LOGI(TAG, "cmd/session start: TRACK/FUSION (snapshot=%d)",
                 (int)mode_manager_get_submode());
    } else {
        bool manual = (mode_manager_oneshot_src() == ONESHOT_MANUAL);   /* 97a M-2 */
        if (!manual) {
            mode_manager_set_oneshot_src(ONESHOT_SESSION);
            mode_manager_set(MODE_COMMAND, resume_sec);
        }
        servo_set_angle_deg(0.0f);
        evlog_record(EV_SERVO_CMD, SRC_SESSION, 0);
        ESP_LOGI(TAG, "cmd/session end: home%s (resume=%ds)",
                 manual ? " (manual COMMAND: mode kept)" : "", resume_sec);
    }
    if (reterr && errsz) reterr[0] = '\0';
    return true;
}

/* POST /api/shake?device_id=XXXX
 * Shake the servo ±10° (boundary-aware) around the current position.
 * Pattern: 3 oscillations, pause 2s, 2 oscillations, return to start.
 * Blocking: HTTP response returns after shake completes (~7s).
 * Only in COMMAND mode. /api/point and /api/mode rejected during shake.
 */
static esp_err_t handler_shake(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;

    /* Mode check. */
    if (mode_manager_get() != MODE_COMMAND) {
        return send_error(req, 403, "mode_is_track",
                          "switch to command mode first");
    }

    /* Rate limit (shared with /api/point). */
    int64_t now = esp_timer_get_time();
    if (now - s_last_point_us < POINT_MIN_INTERVAL_US) {
        return send_error(req, 429, "rate_limited",
                          "min 500ms between commands");
    }

    /* Compute shake bounds from current position. */
    float center = servo_get_angle_deg();
    float hi = fminf(center + 10.0f, SERVO_ANGLE_MAX_DEG);
    float lo = fmaxf(center - 10.0f, SERVO_ANGLE_MIN_DEG);

    ESP_LOGI(TAG, "shake: center=%.1f hi=%.1f lo=%.1f", center, hi, lo);

    /* Set shaking flag — blocks /api/point and /api/mode. */
    s_shaking = true;
    s_last_point_us = now;
    mode_manager_register_command();
    evlog_record(EV_SHAKE_START, 0, (int16_t)center);

    /* Group 1: 3 oscillations (hi-lo-hi-lo-hi-lo). */
    for (int i = 0; i < 3; i++) {
        servo_set_angle_deg(hi);
        vTaskDelay(pdMS_TO_TICKS(400));
        servo_set_angle_deg(lo);
        vTaskDelay(pdMS_TO_TICKS(400));
    }

    /* Return to center and pause. */
    servo_set_angle_deg(center);
    vTaskDelay(pdMS_TO_TICKS(2000));

    /* Group 2: 2 oscillations. */
    for (int i = 0; i < 2; i++) {
        servo_set_angle_deg(hi);
        vTaskDelay(pdMS_TO_TICKS(400));
        servo_set_angle_deg(lo);
        vTaskDelay(pdMS_TO_TICKS(400));
    }

    /* Return to original position. */
    servo_set_angle_deg(center);
    vTaskDelay(pdMS_TO_TICKS(300));  /* let servo settle */

    s_shaking = false;
    ESP_LOGI(TAG, "shake done, back at %.1f", center);
    evlog_record(EV_SHAKE_END, 0, (int16_t)center);

    return send_json_ok(req, "{\"ok\":true}");
}

/* ---- /api/identity_config — F-1b 身份注入端点（写后回读校验+重启生效）
 * 认证与其余端点同款（?device_id=<本板 NVS id>）；GET 返回掩码摘要。 */
static esp_err_t handler_identity_get(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, identity_summary_json());
}

static esp_err_t handler_identity_post(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;

    static char body[1024];   /* 9 字段(最长 broker 128B)远小于 1K；静态避免重栈 */
    if (!read_body(req, body, sizeof(body))) return ESP_OK;

    char v_broker[128], v_user[64], v_pass[64], v_prefix[64], v_expect[24];
    char v_w0s[40], v_w0p[72], v_w1s[40], v_w1p[72];
    const char *broker  = json_get_str(body, "broker",           v_broker, sizeof(v_broker)) && v_broker[0] ? v_broker : NULL;
    const char *user    = json_get_str(body, "user",             v_user,   sizeof(v_user))   && v_user[0]   ? v_user   : NULL;
    const char *pass    = json_get_str(body, "pass",             v_pass,   sizeof(v_pass))   && v_pass[0]   ? v_pass   : NULL;
    const char *prefix  = json_get_str(body, "prefix",           v_prefix, sizeof(v_prefix)) && v_prefix[0] ? v_prefix : NULL;
    const char *expect  = json_get_str(body, "expect_device_id", v_expect, sizeof(v_expect)) && v_expect[0] ? v_expect : NULL;
    const char *w0s     = json_get_str(body, "wifi0_ssid",       v_w0s,    sizeof(v_w0s))    && v_w0s[0]    ? v_w0s    : NULL;
    const char *w0p     = json_get_str(body, "wifi0_pass",       v_w0p,    sizeof(v_w0p))    && v_w0p[0]    ? v_w0p    : NULL;
    const char *w1s     = json_get_str(body, "wifi1_ssid",       v_w1s,    sizeof(v_w1s))    && v_w1s[0]    ? v_w1s    : NULL;
    const char *w1p     = json_get_str(body, "wifi1_pass",       v_w1p,    sizeof(v_w1p))    && v_w1p[0]    ? v_w1p    : NULL;

    /* R26-A1: epd_panel 单键可改（1=4.2 2=5.83 3=7.5），与 MQTT 身份解耦 */
    char v_panel[8];
    const char *panel_s = json_get_str(body, "epd_panel", v_panel,
                                       sizeof(v_panel)) && v_panel[0]
                              ? v_panel : NULL;
    int panel = panel_s ? atoi(panel_s) : 0;
    if (panel && (panel < 1 || panel > 3)) {
        send_error(req, 400, "bad_panel", "epd_panel must be 1(4.2), 2(5.83) or 3(7.5)");
        return ESP_OK;
    }

    /* 半套 MQTT 身份会把脖子打到"NVS user + 旧 prefix"混合态——要动
     * MQTT 身份，user/pass/prefix 必须整套（broker/expect/wifi 可单改） */
    int mq_qty = (user ? 1 : 0) + (pass ? 1 : 0) + (prefix ? 1 : 0);
    if (mq_qty != 0 && mq_qty != 3) {
        send_error(req, 400, "partial_mqtt", "user/pass/prefix must be set together");
        return ESP_OK;
    }

    esp_err_t err = identity_write_all(broker, user, pass, prefix, expect,
                                       w0s, w0p, w1s, w1p);
    if (err != ESP_OK) {
        send_error(req, 500, "nvs_write_failed", esp_err_to_name(err));
        return ESP_OK;
    }
    /* 写后回读校验（89a H-2）：不过不重启，保持可注入状态 */
    if (!identity_verify(broker, user, pass, prefix, expect, w0s, w0p, w1s, w1p)) {
        send_error(req, 500, "verify_failed", "NVS readback mismatch");
        return ESP_OK;
    }
    if (panel && identity_set_epd_panel(panel) != ESP_OK) {
        send_error(req, 500, "panel_write_failed", "epd_panel NVS write failed");
        return ESP_OK;
    }

    ESP_LOGI(TAG, "identity injected+verified, rebooting to apply");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"ok\":true,\"reboot\":\"now\"}");
    vTaskDelay(pdMS_TO_TICKS(1000));  /* 等 response 刷出 socket(500ms 实测偶发截断) */
    esp_restart();
    return ESP_OK;
}

/* ---- Server start ---- */
esp_err_t rest_api_start(void)
{
    if (s_server) {
        ESP_LOGW(TAG, "HTTP server already running");
        return ESP_OK;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.stack_size = 6144;
    config.max_uri_handlers = 24;   /* 20 registered (M1 +2, frame dump +1); over-limit handlers fail silently */
    config.task_priority = configMAX_PRIORITIES - 5;

    esp_err_t err = httpd_start(&s_server, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start: %s", esp_err_to_name(err));
        return err;
    }

    static const httpd_uri_t uri_root = {
        .uri = "/", .method = HTTP_GET, .handler = handler_root
    };
    static const httpd_uri_t uri_ping = {
        .uri = "/api/ping", .method = HTTP_GET, .handler = handler_ping
    };
    static const httpd_uri_t uri_status = {
        .uri = "/api/status", .method = HTTP_GET, .handler = handler_status
    };
    static const httpd_uri_t uri_logs = {
        .uri = "/api/logs", .method = HTTP_GET, .handler = handler_logs
    };
    static const httpd_uri_t uri_events = {
        .uri = "/api/events", .method = HTTP_GET, .handler = handler_events
    };
    static const httpd_uri_t uri_display_post = {
        .uri = "/api/display", .method = HTTP_POST, .handler = handler_display_post
    };
    static const httpd_uri_t uri_display_get = {
        .uri = "/api/display", .method = HTTP_GET, .handler = handler_display_get
    };
    static const httpd_uri_t uri_mode = {
        .uri = "/api/mode", .method = HTTP_POST, .handler = handler_mode
    };
    static const httpd_uri_t uri_radar_get = {
        .uri = "/api/radar", .method = HTTP_GET, .handler = handler_radar_get
    };
    static const httpd_uri_t uri_radar_post = {
        .uri = "/api/radar", .method = HTTP_POST, .handler = handler_radar_post
    };
    static const httpd_uri_t uri_radar_reset = {
        .uri = "/api/radar/reset", .method = HTTP_POST, .handler = handler_radar_reset
    };
    static const httpd_uri_t uri_epd_test = {
        .uri = "/api/epd/test", .method = HTTP_POST, .handler = handler_epd_test
    };
    static const httpd_uri_t uri_epd_wiring = {
        .uri = "/api/epd/wiring", .method = HTTP_POST, .handler = handler_epd_wiring
    };
    static const httpd_uri_t uri_epd_recover = {
        .uri = "/api/epd/recover", .method = HTTP_POST, .handler = handler_epd_recover
    };
    static const httpd_uri_t uri_epd_status = {
        .uri = "/api/epd/status", .method = HTTP_GET, .handler = handler_epd_status
    };
    static const httpd_uri_t uri_epd_frame = {
        .uri = "/api/epd/frame", .method = HTTP_GET, .handler = handler_epd_frame
    };
    static const httpd_uri_t uri_memtest = {
        .uri = "/api/memtest", .method = HTTP_GET, .handler = handler_memtest
    };
    static const httpd_uri_t uri_epd_plane = {
        .uri = "/api/epd/plane", .method = HTTP_POST, .handler = handler_epd_plane
    };
    static const httpd_uri_t uri_epd_sweep = {
        .uri = "/api/epd/sweep", .method = HTTP_POST, .handler = handler_epd_sweep
    };
    static const httpd_uri_t uri_point = {
        .uri = "/api/point", .method = HTTP_POST, .handler = handler_point
    };
    static const httpd_uri_t uri_shake = {
        .uri = "/api/shake", .method = HTTP_POST, .handler = handler_shake
    };
    static const httpd_uri_t uri_options = {
        .uri = "/*", .method = HTTP_OPTIONS, .handler = handler_options
    };
    static const httpd_uri_t uri_identity_get = {
        .uri = "/api/identity_config", .method = HTTP_GET, .handler = handler_identity_get
    };
    static const httpd_uri_t uri_identity_post = {
        .uri = "/api/identity_config", .method = HTTP_POST, .handler = handler_identity_post
    };

    httpd_register_uri_handler(s_server, &uri_root);
    httpd_register_uri_handler(s_server, &uri_ping);
    httpd_register_uri_handler(s_server, &uri_status);
    httpd_register_uri_handler(s_server, &uri_logs);
    httpd_register_uri_handler(s_server, &uri_events);
    httpd_register_uri_handler(s_server, &uri_display_post);
    httpd_register_uri_handler(s_server, &uri_display_get);
    httpd_register_uri_handler(s_server, &uri_mode);
    httpd_register_uri_handler(s_server, &uri_radar_get);
    httpd_register_uri_handler(s_server, &uri_radar_post);
    httpd_register_uri_handler(s_server, &uri_radar_reset);
    httpd_register_uri_handler(s_server, &uri_epd_test);
    httpd_register_uri_handler(s_server, &uri_epd_wiring);
    httpd_register_uri_handler(s_server, &uri_epd_recover);
    httpd_register_uri_handler(s_server, &uri_epd_status);
    httpd_register_uri_handler(s_server, &uri_epd_sweep);
    httpd_register_uri_handler(s_server, &uri_epd_plane);
    httpd_register_uri_handler(s_server, &uri_memtest);
    httpd_register_uri_handler(s_server, &uri_epd_frame);
    httpd_register_uri_handler(s_server, &uri_point);
    httpd_register_uri_handler(s_server, &uri_shake);
    httpd_register_uri_handler(s_server, &uri_identity_get);
    httpd_register_uri_handler(s_server, &uri_identity_post);
    httpd_register_uri_handler(s_server, &uri_options);

    ESP_LOGI(TAG, "REST API started: /api/ping /api/status /api/logs /api/events /api/mode /api/radar /api/radar/reset /api/epd/test /api/point /api/shake /api/identity_config");
    return ESP_OK;
}
