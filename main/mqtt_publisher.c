#include "mqtt_publisher.h"
#include "ota_neck.h"

#include <string.h>
#include <sys/time.h>
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif_sntp.h"
#include "esp_crt_bundle.h"
#include "mqtt_client.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "mqtt_creds.h"
#include "identity.h"
#include "evlog.h"
#include "audio_impact.h"

static const char *TAG = "mqtt";

/* ---- Credentials — single access point (§6.5 fleet-migration note) ----
 * Everything above this function is forbidden from touching mqtt_creds.h;
 * F-1b: 来源已迁 NVS identity（identity.h getter，NVS 优先+mqtt_creds.h
 * 编译期回落）——本函数仍是唯一消费点。 */
typedef struct {
    const char *uri;
    const char *username;
    const char *password;
    const char *robot_prefix;   /* e.g. "arthur139/redwolf" */
    const char *expect_device_id;  /* NVS id of the board this block is for */
} neck_creds_t;

static const neck_creds_t *get_creds(void)
{
    static neck_creds_t c;
    static bool inited = false;
    if (!inited) {
        c.uri              = identity_mqtt_broker();
        c.username         = identity_mqtt_user();
        c.password         = identity_mqtt_pass();
        c.robot_prefix     = identity_mqtt_prefix();
        c.expect_device_id = identity_expect_device_id();
        inited = true;
    }
    return &c;
}

/* Event queue depth: events are edge-triggered (a few per minute at most);
 * 16 slots only need to absorb short broker outages. Overflow ⇒ drop. */
#define EVT_QUEUE_LEN 16

typedef struct {
    mqtt_event_type_t type;
    uint32_t seq;
    uint32_t sec;
    uint32_t usec;
    uint32_t range_mm;
    int16_t  az_deg;
    uint8_t  conf;
    int16_t  spread_mm;   /* fall diag (lying: duration_s); <0 ⇒ omitted */
    int16_t  runs;        /* fall diag; <0 ⇒ omitted */
    bool     has_aud;
    audio_impact_summary_t aud;
} neck_evt_t;

static const char *evt_type_str(mqtt_event_type_t t)
{
    switch (t) {
    case MQTT_EVT_ZONE_ENTER:   return "zone_enter";
    case MQTT_EVT_ZONE_LEAVE:   return "zone_leave";
    case MQTT_EVT_RADAR_ONLINE: return "radar_online";
    case MQTT_EVT_RADAR_OFFLINE:return "radar_offline";
    case MQTT_EVT_FALL_SUSPECT: return "fall_suspect";
    case MQTT_EVT_FALL_CLEAR:   return "fall_clear";
    case MQTT_EVT_LYING_SUSPECT:return "lying_suspect";
    case MQTT_EVT_STILL_ALARM:  return "still_alarm";
    case MQTT_EVT_STILL_RECOVER:return "still_recover";
    case MQTT_EVT_IN_BED_STILL: return "in_bed_still";
    default:                    return "?";
    }
}

/* Payload contract (49 §4.3, frozen): field order boots..conf never
 * changes; new data rides as extra fields appended after conf, and only
 * for the event types it belongs to (fall diagnostics). */
static bool evt_is_fall(mqtt_event_type_t t)
{
    return t == MQTT_EVT_FALL_SUSPECT || t == MQTT_EVT_FALL_CLEAR;
}

/* After this epoch we consider SNTP synced (fail-safe: unsynced ⇒ sec=0). */
#define TIME_SYNC_MIN_SEC 1577836800LL   /* 2020-01-01 */

static QueueHandle_t s_evtq;
static esp_mqtt_client_handle_t s_client;
static volatile bool s_connected;
static uint32_t s_seq;
static uint32_t s_dropped;
static char s_topic_events[64];
static char s_topic_online[64];
static char s_topic_cfg[64];
static char s_topic_display[64];
static char s_topic_ota[64];
static char s_topic_point[64];   /* 92 R27: cmd/point 下行 */
static char s_topic_session[64]; /* 96-S1: cmd/session 下行 */
static char s_topic_wake[64];    /* 97: cmd/wake_cfg 下行（guardian 双发） */

/* R26-D（11-21④ 竞态根治）：online 发布移出 CONNECTED 回调——回调内
 * esp_mqtt_client_publish 的入队存在间歇性静默失败（08:06 实案：会话活、
 * 发布丢、guardian 无从感知重启）。本任务上下文发布 + PUBACK 记账
 * （MQTT_EVENT_PUBLISHED 消账）+3 次重试 + 首个 keepalive 周期后兜底补发
 * （retained 幂等零成本）。 */
static TaskHandle_t s_online_task;
static volatile int  s_online_msg_id = -1;
static volatile bool s_online_acked = true;

static void online_pub_task(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        /* 11-23 存活案：CONNECTED 事件后立即注入订阅/发布会与 CONNACK
         * 收尾竞态→连接刚建即被 EOF 掐死（0x8008×2-3 轮后偶然存活，
         * 三连复现）。歇 1s 让客户端完全就绪再动手。 */
        vTaskDelay(pdMS_TO_TICKS(1000));

        /* 订阅三通道（串行+间隔，避开 esp-mqtt 报文分配竞态） */
        esp_mqtt_client_subscribe(s_client, s_topic_cfg, 1);
        vTaskDelay(pdMS_TO_TICKS(50));
        esp_mqtt_client_subscribe(s_client, s_topic_display, 1);
        vTaskDelay(pdMS_TO_TICKS(50));
        esp_mqtt_client_subscribe(s_client, s_topic_ota, 1);
        vTaskDelay(pdMS_TO_TICKS(50));
        esp_mqtt_client_subscribe(s_client, s_topic_point, 1);
        vTaskDelay(pdMS_TO_TICKS(50));
        int rc_sess = esp_mqtt_client_subscribe(s_client, s_topic_session, 1);   /* 96-S1 */
        ESP_LOGI(TAG, "subscribe session '%s' rc=%d", s_topic_session, rc_sess);
        vTaskDelay(pdMS_TO_TICKS(50));
        esp_mqtt_client_subscribe(s_client, s_topic_wake, 1);   /* 97 */
        vTaskDelay(pdMS_TO_TICKS(50));

        /* R26-B2/B3：boot 上报 + mark_valid（WiFi+MQTT 首连=生命体征） */
        {
            extern const char *mqtt_publisher_prefix(void);
            const char *pfx = mqtt_publisher_prefix();
            ota_neck_boot_check(pfx);
            ota_neck_mark_valid(pfx);
        }
        ESP_LOGI(TAG, "connected; subs cfg+display+ota; boot report done; "
                 "heap free=%u min=%u",
                 (unsigned)esp_get_free_heap_size(),
                 (unsigned)esp_get_minimum_free_heap_size());

        s_online_acked = false;
        for (int attempt = 1; attempt <= 3 && !s_online_acked; attempt++) {
            int id = esp_mqtt_client_publish(s_client, s_topic_online,
                                             "1", 1, 1, 1);
            s_online_msg_id = id;
            ESP_LOGI(TAG, "online publish attempt %d -> msg_id %d",
                     attempt, id);
            if (id < 0) {
                vTaskDelay(pdMS_TO_TICKS(500));
                continue;
            }
            for (int i = 0; i < 30 && !s_online_acked; i++)
                vTaskDelay(pdMS_TO_TICKS(100));
            if (!s_online_acked)
                ESP_LOGW(TAG, "online PUBACK timeout (attempt %d)", attempt);
        }
        if (!s_online_acked)
            ESP_LOGE(TAG, "online publish UNACKED after 3 attempts");
        /* R26-D3：keepalive 周期后仍未确认则补发一次 */
        vTaskDelay(pdMS_TO_TICKS(65000));
        if (!s_online_acked) {
            esp_mqtt_client_publish(s_client, s_topic_online, "1", 1, 1, 1);
            ESP_LOGW(TAG, "online keepalive re-publish (R26-D3)");
        }
    }
}
static char s_client_id[24];
static bool s_started;

/* 97：SNTP 同步回调——夜间窗门控前提（未同步=非夜间，L-3） */
static void on_sntp_sync(struct timeval *tv)
{
    (void)tv;
    extern void radar_turn_set_time_synced(void);
    radar_turn_set_time_synced();
}
static mqtt_cfg_cb_t s_cfg_cb;
static mqtt_cfg_cb_t s_display_cb;   /* 74-M1 cmd/display,同签名 */

extern char g_device_id[8];   /* main.c — 6-char NVS identity */

static void on_ip_got(void *arg, esp_event_base_t base, int32_t id, void *data);

static void mqtt_event_handler(void *arg, esp_event_base_t base,
                               int32_t id, void *data)
{
    esp_mqtt_event_t *e = (esp_mqtt_event_t *)data;
    switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_CONNECTED:
        s_connected = true;
        {   /* R26-D1: 发布移交 online_pub_task（回调外） */
            static bool task_created = false;
            if (!task_created) {
                task_created = true;
                xTaskCreate(online_pub_task, "online_pub", 4096, NULL, 3,
                            &s_online_task);
            }
            xTaskNotifyGive(s_online_task);
        }
        /* R26-B1/D1 修订（11-22 实案）：回调内连发 subscribe 存在 esp-mqtt
         * 报文分配竞态——第三发（ota）稳定阵亡（"Subscribe message cannot
         * be created"，昨日误判噪音实为此案）。订阅/发布/OTA boot 全部
         * 收进 online_pub_task 串行执行。 */
        break;
    case MQTT_EVENT_DISCONNECTED:
        s_connected = false;
        ESP_LOGW(TAG, "disconnected");
        break;
    case MQTT_EVENT_PUBLISHED:
        if (e->msg_id == s_online_msg_id) {
            s_online_acked = true;
            ESP_LOGI(TAG, "online PUBACK ok (msg_id %d)", e->msg_id);
        }
        break;
    case MQTT_EVENT_DATA:
        if (e->topic && e->topic_len > 0 &&
            strncmp(e->topic, s_topic_cfg, e->topic_len) == 0 &&
            s_topic_cfg[e->topic_len] == '\0') {
            /* data is not null-terminated — copy to a stack buffer. */
            char buf[192];
            int n = e->data_len < (int)sizeof(buf) - 1
                        ? e->data_len : (int)sizeof(buf) - 1;
            memcpy(buf, e->data, n);
            buf[n] = '\0';
            if (s_cfg_cb) s_cfg_cb(buf, n);
        }
        /* R26-B1:cmd/ota 下行——handle_cmd 只做解析+校验+起任务，回调安全 */
        if (e->topic && e->topic_len > 0 &&
            strncmp(e->topic, s_topic_ota, e->topic_len) == 0 &&
            s_topic_ota[e->topic_len] == '\0') {
            int len = e->data_len;
            char *buf = malloc(len + 1);
            if (buf) {
                memcpy(buf, e->data, len);
                buf[len] = '\0';
                extern const char *mqtt_publisher_prefix(void);
                ota_neck_handle_cmd(buf, len, mqtt_publisher_prefix());
                free(buf);
            }
        }
        /* 74-M1:cmd/display 下行(载荷与 REST /api/display 同构,可达 1KB
         * — medgrid 7 天)。堆拷贝避栈溢出。 */
        if (s_display_cb && e->topic && e->topic_len > 0 &&
            strncmp(e->topic, s_topic_display, e->topic_len) == 0 &&
            s_topic_display[e->topic_len] == '\0') {
            int len = e->data_len;
            char *buf = malloc(len + 1);
            if (buf) {
                memcpy(buf, e->data, len);
                buf[len] = '\0';
                s_display_cb(buf, len);
                free(buf);
            }
        }
        /* 92 R27: cmd/point 下行——one-shot 转向（rest_api 的
         * neck_point_mqtt 复用 dir_map/shake/限速语义）。载荷小，栈拷贝。 */
        if (e->topic && e->topic_len > 0 &&
            strncmp(e->topic, s_topic_point, e->topic_len) == 0 &&
            s_topic_point[e->topic_len] == '\0') {
            char buf[96];
            int n = e->data_len < (int)sizeof(buf) - 1
                        ? e->data_len : (int)sizeof(buf) - 1;
            memcpy(buf, e->data, n);
            buf[n] = '\0';
            extern bool neck_point_mqtt(const char *, char *, size_t);
            char err[24];
            if (!neck_point_mqtt(buf, err, sizeof(err))) {
                ESP_LOGW(TAG, "cmd/point rejected: %s", err);
            }
        }
        /* 97: cmd/wake_cfg 下行（guardian 双发；只取 radar_turn 5 字段） */
        if (e->topic && e->topic_len > 0 &&
            strncmp(e->topic, s_topic_wake, e->topic_len) == 0 &&
            s_topic_wake[e->topic_len] == '\0') {
            int len = e->data_len;
            char *buf = malloc(len + 1);
            if (buf) {
                memcpy(buf, e->data, len);
                buf[len] = '\0';
                extern void radar_turn_on_wake_cfg(const char *);
                radar_turn_on_wake_cfg(buf);
                free(buf);
            }
        }
        /* 96-S1: cmd/session 下行（会话 start→强制 FUSION / end→归位） */
        if (e->topic && e->topic_len > 0 &&
            strncmp(e->topic, s_topic_session, e->topic_len) == 0 &&
            s_topic_session[e->topic_len] == '\0') {
            char buf[64];
            int n = e->data_len < (int)sizeof(buf) - 1
                        ? e->data_len : (int)sizeof(buf) - 1;
            memcpy(buf, e->data, n);
            buf[n] = '\0';
            extern bool neck_session_mqtt(const char *, char *, size_t);
            char err[24];
            if (!neck_session_mqtt(buf, err, sizeof(err))) {
                ESP_LOGW(TAG, "cmd/session: %s", err);
            }
        }
        break;
    case MQTT_EVENT_ERROR:
        if (e->error_handle->error_type == MQTT_ERROR_TYPE_ESP_TLS) {
            ESP_LOGE(TAG, "TLS error (0x%x)", e->error_handle->esp_tls_last_esp_err);
        } else if (e->error_handle->error_type == MQTT_ERROR_TYPE_CONNECTION_REFUSED) {
            ESP_LOGE(TAG, "connection refused (auth?)");
        } else {
            ESP_LOGE(TAG, "mqtt error type=%d", e->error_handle->error_type);
        }
        break;
    default:
        break;
    }
}

static void publisher_task(void *arg)
{
    neck_evt_t evt;
    char payload[384];
    char topic[80];
    static int s_max_payload = 0;
    while (true) {
        if (xQueueReceive(s_evtq, &evt, portMAX_DELAY) != pdTRUE) continue;

        if (!s_connected) {
            /* Event semantics (D7 spirit): a stale zone_enter replayed
             * after reconnect is worse than a dropped one. */
            s_dropped++;
            ESP_LOGW(TAG, "drop %s seq=%u (not connected), dropped=%u",
                     evt_type_str(evt.type), evt.seq, s_dropped);
            continue;
        }

        int cap = (int)sizeof(payload);
        int n = snprintf(payload, cap,
            "{\"boots\":%lu,\"seq\":%lu,\"sec\":%lu,\"usec\":%lu,"
            "\"type\":\"%s\",\"range_mm\":%lu,\"az_deg\":%d,\"conf\":%u",
            (unsigned long)evlog_get_boot_count(),
            (unsigned long)evt.seq,
            (unsigned long)evt.sec, (unsigned long)evt.usec,
            evt_type_str(evt.type),
            (unsigned long)evt.range_mm, evt.az_deg, evt.conf);
        if (n < 0) n = 0;
        if (n >= cap) n = cap - 1;

        if (evt_is_fall(evt.type) && evt.spread_mm >= 0 && n < cap - 1) {
            int w = snprintf(payload + n, cap - n, ",\"spread_mm\":%d", evt.spread_mm);
            if (w > 0) n = (n + w < cap) ? n + w : cap - 1;
        }
        if (evt_is_fall(evt.type) && evt.runs >= 0 && n < cap - 1) {
            int w = snprintf(payload + n, cap - n, ",\"runs\":%d", evt.runs);
            if (w > 0) n = (n + w < cap) ? n + w : cap - 1;
        }
        if (evt.type == MQTT_EVT_LYING_SUSPECT && evt.spread_mm >= 0 && n < cap - 1) {
            int w = snprintf(payload + n, cap - n, ",\"duration_s\":%d", evt.spread_mm);
            if (w > 0) n = (n + w < cap) ? n + w : cap - 1;
        }
        if (evt.has_aud && n < cap - 1) {
            int w = snprintf(payload + n, cap - n,
                ",\"aud_imp_db\":%d,\"aud_crest\":%u,\"aud_ago_ms\":%d,"
                "\"aud_az\":%d,\"aud_match\":%d,\"aud_speech\":%u,\"aud_sess\":%u",
                evt.aud.imp_db, (unsigned)evt.aud.crest_x10, evt.aud.ago_ms,
                evt.aud.az_deg, evt.aud.az_match,
                (unsigned)evt.aud.speech_cnt, (unsigned)evt.aud.in_session);
            if (w > 0) n = (n + w < cap) ? n + w : cap - 1;
        }
        if (n < cap - 1) {
            int w = snprintf(payload + n, cap - n, "}");
            if (w > 0) n = (n + w < cap) ? n + w : cap - 1;
        } else {
            payload[cap - 2] = '}';
            payload[cap - 1] = '\0';
            n = cap - 1;
        }
        if (n > s_max_payload) {
            s_max_payload = n;
            ESP_LOGI(TAG, "payload peak len=%d/%dB (%s)",
                     s_max_payload, cap, evt_type_str(evt.type));
        }

        snprintf(topic, sizeof(topic), "%s", s_topic_events);
        int msg_id = esp_mqtt_client_publish(s_client, topic, payload, n, 1, 0);
        if (msg_id < 0) {
            s_dropped++;
            ESP_LOGW(TAG, "publish %s seq=%u failed (%d), dropped=%u",
                     evt_type_str(evt.type), evt.seq, msg_id, s_dropped);
        } else {
            ESP_LOGI(TAG, "→ %s (%dB) %s", evt_type_str(evt.type), n, payload);
        }
    }
}

static void on_ip_got(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base; (void)id; (void)data;
    if (s_started) return;
    s_started = true;

    /* SNTP for epoch timestamps in the event payload (unsynced ⇒ sec=0). */
    esp_sntp_config_t sntp_cfg =
        ESP_NETIF_SNTP_DEFAULT_CONFIG("ntp.aliyun.com");
    /* 97：同步回调置 time_synced（夜间窗门控前提；未同步=非夜间 L-3） */
    sntp_cfg.sync_cb = on_sntp_sync;
    esp_netif_sntp_init(&sntp_cfg);   /* .start=true: service starts now */

    esp_mqtt_client_start(s_client);
    ESP_LOGI(TAG, "start: %s user=%s prefix=%s heap free=%u",
             get_creds()->uri, get_creds()->username, get_creds()->robot_prefix,
             (unsigned)esp_get_free_heap_size());
}

void mqtt_publisher_init(void)
{
    const neck_creds_t *c = get_creds();

    /* Identity guard: creds blocks move between boards at flash time —
     * refuse to publish under a robot's name from the wrong board, or a
     * wrong ACTIVE block would silently pollute that robot's tree (this
     * happened 2026-10-26: bench ran as heizai for a night). */
    if (strcmp(g_device_id, c->expect_device_id) != 0) {
        ESP_LOGE(TAG,
                 "device ID mismatch: board \"%s\" != creds \"%s\" (user %s) "
                 "— MQTT publisher DISABLED, nothing will be published",
                 g_device_id, c->expect_device_id, c->username);
        return;
    }

    snprintf(s_topic_events, sizeof(s_topic_events), "%s/neck/events", c->robot_prefix);
    snprintf(s_topic_online, sizeof(s_topic_online), "%s/neck/state/online", c->robot_prefix);
    snprintf(s_topic_cfg, sizeof(s_topic_cfg), "%s/cmd/cfg_set", c->robot_prefix);
    snprintf(s_topic_display, sizeof(s_topic_display), "%s/cmd/display", c->robot_prefix);
    snprintf(s_topic_ota, sizeof(s_topic_ota), "%s/cmd/ota", c->robot_prefix);   /* 11-22 破案: 此行自 11-11 起缺失, s_topic_ota 恒空串 */
    snprintf(s_topic_point, sizeof(s_topic_point), "%s/cmd/point", c->robot_prefix);
    snprintf(s_topic_session, sizeof(s_topic_session), "%s/cmd/session", c->robot_prefix);
    snprintf(s_topic_wake, sizeof(s_topic_wake), "%s/cmd/wake_cfg", c->robot_prefix);
    snprintf(s_client_id, sizeof(s_client_id), "neck-%s",
             g_device_id[0] ? g_device_id : "esp32");

    s_evtq = xQueueCreate(EVT_QUEUE_LEN, sizeof(neck_evt_t));

    esp_mqtt_client_config_t cfg = {
        .broker.address.uri = c->uri,
        .broker.verification.crt_bundle_attach = esp_crt_bundle_attach,
        .credentials.username = c->username,
        .credentials.client_id = s_client_id,
        .credentials.authentication.password = c->password,
        .session.last_will = {
            .topic = s_topic_online,
            .msg = "0",
            .msg_len = 1,
            .qos = 1,
            .retain = true,
        },
        .session.keepalive = 60,
        .network.reconnect_timeout_ms = 5000,
        .buffer.size = 4096,   /* dash 载荷 ~1000B + MQTT 开销
                                 * 超 1024 默认值被截断=bad json */
    };
    s_client = esp_mqtt_client_init(&cfg);
    if (!s_client) {
        ESP_LOGE(TAG, "esp_mqtt_client_init failed — MQTT disabled");
        return;
    }
    esp_mqtt_client_register_event(s_client, MQTT_EVENT_ANY,
                                   mqtt_event_handler, NULL);

    /* Connect only once WiFi has an IP (esp_mqtt auto-reconnects after). */
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &on_ip_got, NULL, NULL));

    xTaskCreate(publisher_task, "mqtt_pub", 4096, NULL, 4, NULL);
    ESP_LOGI(TAG, "init: events→%s online→%s (connect deferred until IP)",
             s_topic_events, s_topic_online);
}

bool mqtt_publish_event(mqtt_event_type_t type, uint32_t range_mm,
                        int16_t az_deg, uint8_t conf)
{
    return mqtt_publish_event_diag(type, range_mm, az_deg, conf, -1, -1);
}

bool mqtt_publish_event_diag(mqtt_event_type_t type, uint32_t range_mm,
                             int16_t az_deg, uint8_t conf,
                             int16_t spread_mm, int16_t runs)
{
    if (!s_evtq) return false;

    neck_evt_t evt = {
        .type = type,
        .seq = ++s_seq,
        .range_mm = range_mm,
        .az_deg = az_deg,
        .conf = conf,
        .spread_mm = spread_mm,
        .runs = runs,
        .has_aud = false,
    };
    if (type == MQTT_EVT_FALL_SUSPECT || type == MQTT_EVT_LYING_SUSPECT) {
        audio_impact_query(az_deg, &evt.aud);
        evt.has_aud = true;
    }
    struct timeval tv;
    gettimeofday(&tv, NULL);
    if (tv.tv_sec >= TIME_SYNC_MIN_SEC) {
        evt.sec = (uint32_t)tv.tv_sec;
        evt.usec = (uint32_t)tv.tv_usec;
    }
    /* else stays 0/0 — consumer treats unsynced timestamps as absent. */

    if (xQueueSend(s_evtq, &evt, 0) != pdTRUE) {
        s_dropped++;
        ESP_LOGW(TAG, "queue full — %s dropped (%u total)",
                 evt_type_str(type), s_dropped);
        return false;
    }
    return true;
}

bool mqtt_publisher_is_connected(void) { return s_connected; }
uint32_t mqtt_publisher_seq(void) { return s_seq; }
uint32_t mqtt_publisher_dropped(void) { return s_dropped; }

void mqtt_publisher_set_cfg_handler(mqtt_cfg_cb_t cb) { s_cfg_cb = cb; }

void mqtt_publisher_suspend(void)
{
    /* R26-B1：OTA 下载前的第二 TLS 与 MQTT TLS 并存会超出内部 RAM
     * （11-22 实案：双 TLS 分配失败 0x801a 两连俱亡）。下载前停
     * MQTT——下完即重启，无需共存。 */
    if (s_client) {
        esp_mqtt_client_stop(s_client);
        s_connected = false;
        ESP_LOGW(TAG, "mqtt suspended (ota download)");
    }
}

void mqtt_publisher_set_display_handler(mqtt_cfg_cb_t cb) { s_display_cb = cb; }

bool mqtt_publisher_publish_raw(const char *topic, const char *payload,
                                int qos, int retain)
{
    if (!s_connected || !s_client) return false;
    return esp_mqtt_client_publish(s_client, topic, payload, 0, qos,
                                   retain) >= 0;
}

const char *mqtt_publisher_prefix(void) { return get_creds()->robot_prefix; }
