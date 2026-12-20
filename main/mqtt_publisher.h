/* mqtt_publisher.h — neck-event MQTT publisher for docs/48 Tier 1.
 *
 * Publishes zone/radar-lifecycle events as non-retained QoS1 JSON to
 * <prefix>/neck/events, plus a retained <prefix>/neck/state/online
 * heartbeat with an LWT of "0" (§5.1).
 *
 * Non-blocking rule (§6.1): producers (radar task) only enqueue to an
 * internal FreeRTOS queue; the dedicated publisher task does the actual
 * esp_mqtt calls. Queue full / broker down ⇒ events are dropped and
 * counted — never block the 5 Hz sensing loop, servo or REST. */
#ifndef MQTT_PUBLISHER_H
#define MQTT_PUBLISHER_H

#include <stdbool.h>
#include <stdint.h>
#include <sys/time.h>

/* v1 event types (§5.3 — only add, never rename; consumers must ignore
 * unknown types). String forms live in mqtt_publisher.c. */
typedef enum {
    MQTT_EVT_ZONE_ENTER = 0,
    MQTT_EVT_ZONE_LEAVE,
    MQTT_EVT_RADAR_ONLINE,
    MQTT_EVT_RADAR_OFFLINE,
    /* docs/52 P0-1: fall/still detection events (algorithms already live
     * in radar.c; these make them leave the device). */
    MQTT_EVT_FALL_SUSPECT,
    MQTT_EVT_FALL_CLEAR,
    MQTT_EVT_LYING_SUSPECT,
    MQTT_EVT_STILL_ALARM,
    MQTT_EVT_STILL_RECOVER,
    /* Reserved enum slot for P0-2 bed-zone suppression (no producer yet). */
    MQTT_EVT_IN_BED_STILL,
} mqtt_event_type_t;

/* One-time setup: queue + publisher task + IP-event hook. Connects once
 * WiFi has an IP. Call from app_main after wifi_init(). SNTP 由 app 侧
 * 启动(2026-12-20 起不再随本模块——门卫拒连的板子也要有正确时钟)。 */
void mqtt_publisher_init(void);

/* SNTP 同步回调：app 起 SNTP 时挂上，97 夜间窗门控依赖此置位。 */
void mqtt_publisher_on_sntp_sync(struct timeval *tv);

/* Enqueue an event (timestamped now). Never blocks; returns false when
 * the queue is full (event dropped, counted in mqtt_publisher_dropped). */
bool mqtt_publish_event(mqtt_event_type_t type, uint32_t range_mm,
                        int16_t az_deg, uint8_t conf);

/* Variant carrying fall-detector diagnostics, serialized as trailing
 * optional fields ("spread_mm"/"runs", after the frozen field sequence,
 * fall event types only; negative value ⇒ field omitted) — P0-2
 * bed-zone calibration data. */
bool mqtt_publish_event_diag(mqtt_event_type_t type, uint32_t range_mm,
                             int16_t az_deg, uint8_t conf,
                             int16_t spread_mm, int16_t runs);

bool mqtt_publisher_is_connected(void);

/* Last assigned sequence number (dedup key low half, §5.2). */
uint32_t mqtt_publisher_seq(void);

/* Events dropped (queue full / not connected) since boot. */
uint32_t mqtt_publisher_dropped(void);

/* docs/52 P0-6: product-config channel. The publisher subscribes to
 * <prefix>/cmd/cfg_set and forwards payloads to the registered handler
 * (called on the mqtt task — keep it light). */
typedef void (*mqtt_cfg_cb_t)(const char *payload, int len);
void mqtt_publisher_set_cfg_handler(mqtt_cfg_cb_t cb);

/* docs/74 M1: display channel — <prefix>/cmd/display 载荷与 REST
 * /api/display 同构(§4 schema),转发给注册方(mqtt task 上回调)。 */
void mqtt_publisher_set_display_handler(mqtt_cfg_cb_t cb);

/* Fire-and-forget publish of an arbitrary topic/payload (thread-safe;
 * used for cfg receipts). Returns false when not connected. */
bool mqtt_publisher_publish_raw(const char *topic, const char *payload,
                                int qos, int retain);

/* Robot prefix ("family/robot") for building arbitrary topics. */
const char *mqtt_publisher_prefix(void);
void mqtt_publisher_suspend(void);   /* R26-B1: OTA 前停 MQTT（双 TLS 内部 RAM 限制） */

#endif /* MQTT_PUBLISHER_H */
