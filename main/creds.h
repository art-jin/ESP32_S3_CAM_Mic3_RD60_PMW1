/* creds.h — 编译期凭据的可选包含（F-1 release，docs/104 步骤 1）。
 *
 * mqtt_creds.h / wifi_creds.h 是开发者本机的 gitignored 文件。存在时沿用
 * 旧语义（identity.c 的 NVS 优先 + 编译期回落）；不存在时按"空身份 +
 * 固定 broker 地址"构建——release 固件零凭据是构造上保证的：空身份开机
 * 进配对模式（95-A），身份与 WiFi 全部经局域网 REST / CAM 配对注入 NVS。
 */
#pragma once

#if __has_include("mqtt_creds.h")
#include "mqtt_creds.h"
#else
#define MQTT_BROKER_URI        "mqtts://mqtt.kincal.cn:8883"
#define MQTT_USERNAME          ""
#define MQTT_PASSWORD          ""
#define MQTT_ROBOT_PREFIX      ""
#define MQTT_EXPECT_DEVICE_ID  ""
#endif

#if __has_include("wifi_creds.h")
#include "wifi_creds.h"
#else
#define WIFI0_SSID       ""
#define WIFI0_PASSWORD   ""
#define WIFI0_USE_STATIC 0
#define WIFI1_SSID       ""
#define WIFI1_PASSWORD   ""
#define WIFI1_USE_STATIC 0
#define STATIC_IP_ADDR    "0.0.0.0"
#define STATIC_IP_GW      "0.0.0.0"
#define STATIC_IP_NETMASK "0.0.0.0"
#define STATIC_IP_DNS     "0.0.0.0"
#endif
