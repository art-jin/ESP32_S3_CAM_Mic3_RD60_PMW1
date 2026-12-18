# 新机器人开号 SOP v2（脖子 + 机身 + 云端，全链）

> 沉淀自 2026-12-14/15 redwolf（红太狼）两天全流程：换脖子板 → 迁租户 → 机身合体 → 自建小智 → 喇叭排查。
> 前例: redwolf 09-08 / heizai 09-20 / greywolf 10-27 / anan 11-04 / redwolf 12-14（v2 首次全链）。
> **下次对象 = heizai**（12-15 现状：脖子+机身均离线；broker 用户 `arthur139_heizai_neck`/`arthur139_heizai` 在；guardian 户缺 `mac`；自建小智无 agent）。
> 跨仓单一事实源 `../Hermes_ESP32_MQTT/docs/48`（§15 照步登记）。原 v1 见 `neck-provisioning-sop.md`。

---

## 0. 总览：一台完整机器人 = 6 层，缺一层都"不完整"

| 层 | 载体 | 验收手段 | 本次踩坑 |
|---|---|---|---|
| ① 脖子固件 | RD60 仓 `idf.py flash`（首烧 USB）/ OTA | `/api/status` 五外设 | 扩展板错位 1 格 → 全死 |
| ② 脖子身份 | `/api/identity_config` → NVS | `provisioned:true` + broker retained | Device ID 新板要新生成 |
| ③ 机身固件 | ov5640 仓变体 build + USB-JTAG 刷 | `/api/identity_config` 存在 | 旧固件无该端点=编译期身份 |
| ④ 机身身份 | 同端点注入 prefix/ota_url/neck 四件 | `provisioned:true` + 自建 OTA 门 | **auto-pair 重启循环** |
| ⑤ 云端三处 | broker + guardian + KinCal | guardian `mode=LIVE` + KinCal 页无 unknown | KinCal/guardian 户必须成对 |
| ⑥ 自建小智 | manager API 建 agent + 绑 MAC | 语音问答 + guardian MCP 日志 | manager token 12h 过期 |

---

## 1. 坑清单（按踩的顺序，每条都是实测）

### 硬件/装配（4 条）
1. **EXB 扩展板双母座**：核心板必须插 `P1/P2`（"ESP32-S3-CAM 核心板接口"）；错位 1 格落到 `P3/P4` 侧 → 舵机不转、3DMIC 三路死电平（`ac 937/937/937 ρ01=1.00`）、雷达 `rx=0B stray=0`、插扩展板 USBC1 也不枚举。**症状=左侧排针全部外设同时死，右侧全活** → 先查主板对齐。
   - **新板首烧 USB 不枚举**（12-18 doctor 实录，redwolf 新板同款）：USBC1 走 ESP32-S3 **原生 USB**，出厂固件控制台在 UART0、不开 USB-Serial-JTAG → Mac 看不到任何设备。处置：**按住 BOOT(IO0) → 点一下 RST(EN) 松开 → 松开 BOOT** → ROM 下载模式枚举 `/dev/cu.usbmodem*`（ioreg 见 `idVendor 12346`）。烧入本固件（`CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG=y`）后上电自枚举，不再按键。pyserial 复位抓横幅时 **DTR 必须全程 False**（置 True = IO0 拉低 = 又进下载模式）；zsh 下 `ls a* b*` 一个不匹配整条失败，用 `ls /dev/cu.* | grep`；别用 `head` 截 `idf.py flash` 输出（SIGPIPE 会中断烧录，用 `tail`）。
   - **外设 5V 三联征**（12-18 doctor 实录）：舵机 PWM 正常但不转 + 雷达 `rx=0B` + 屏 BUSY 恒低/刷新 14 ms 即中止 → 三个都是**外设 5V 轨**（USBC1 经 D1 供电，核心板口只供核心板）的客户；三麦走 3V3 所以半活，别被它误导为"排针通了"。先确认线在 USBC1、电源开关/DC 口状态，再量舵机座 5V。
2. **P7/P8 跳帽必拔**：扩展板电位器跳帽 `P7`=GPIO1、DHT11 跳帽 `P8`=GPIO2，撞 3DMIC `DAT1/CLK1`。
3. **屏驱动板 CS/RST 接反**：v1.4 板 `CS1→GPIO15`、`RST→GPIO16`；接反症状 `busy_pullup=0` 恒低 + `UPDATE_ENGAGED=0` + `clear_ms≈15.7s` 空超时。FPC 反面试插会现 `busy_idle=0`（GND 镜像）——**正面才对**。`epd_panel=2` 探针对 4.2 屏无意义，别用它判极性。
4. **喇叭无声先信 A/B，别信推断**：软件全绿（codec/PA `PIN_4=1`/I2S/解码）仍无声时，回读 `esp_io_expander_get_level(PIN_4)` 返回 `bit4=0`——这次是扩展板/PA 使能**接触不良**，拆动后恢复。用户说"之前有声"要当真：切云端对照时固件变量没排除，**必须刷回旧固件做真 A/B**。

### 脖子身份（2 条）
5. **Device ID 新板新生成，不沿用旧板**（redwolf `4T1VMF`→`X6FTYO`，用户裁决）。身份走 `/api/identity_config` 注入 NVS，**不改 creds 块不重编**；注入后 broker retained `neck/state/online=1`。
6. **broker ACL 改动铁律**：`cat >` 原地写保 inode + `kill -HUP 1` + **容器内 grep 验证**。旧用户清理前先备份（`passwords.txt.bak-*`/`acl.conf.bak-*`）。

### 租户/云端（4 条）
7. **KinCal 户与 guardian 户必须成对**：只建 KinCal 侧 → 家庭设置页 `unknown family user01family`。KinCal 户走浏览器 `/h5/anban/create`（family 名精确）；guardian 户走 `households.yml` 原地写 + 重启。
8. **guardian 户最小形态也要带 `role/mac/screen`**：缺 `mac` → 机身 MCP 连上也解析不到 robot；缺户级 `kincal_short_code` → `overlay_repush` 第 211 行静默跳推（只写 robot 级不够）。
9. **KinCal 设备别绑 Kindle**：脖子屏用 `anban42` 类型设备（短码如 `TJJVB8`）走 guardian 推屏；两台 Kindle 是 Kindle 推屏用的，绑错会套错模板。`api_key` 按 82 K5 = `openssl rand -hex 32` 直写 `anban_robots.api_key`（代码里无生成器）。
10. **mount_height 走 robot 级端点**：`POST /config/v1/personality/{family} {robot, mount_height_m}`——户级 `PATCH /household/{family}` 不收该键（BAD_FIELD）。枚举派生规则 `<1.0 desk / <1.3 counter / <1.5 tall / ≥1.5 high`；**desk/counter 档 fall 告警 log-only**。

### 机身固件/身份（3 条）
11. **ov5640 仓 set-target 陷阱**：`ln -sf sdkconfig.<variant>` 后 `idf.py set-target` 会把符号链接替换成普通文件并**重置身份**，必须 sed 回填四元组（broker/user/pass/client_id/prefix）+ `CONFIG_OTA_URL` + `PIG_NECK_BASE_URL`，再 `strings build/*.bin | grep` 验证烧入。
12. **`neck_devid` 注入触发 auto-pair 重启循环**（根修 CAM `2026121501`）：`auto_trigger_task` 开机 8s 无条件配对，脖子已配好时 `esp_wifi_set_config` 撞 `ESP_ERR_WIFI_STATE` → `ESP_ERROR_CHECK` abort → 每 17s 重启。**已修**：先探 `neck_url/api/ping`，200=跳过。空串 NVS 不写 → 该字段无法经 REST 清除，只能走代码。
13. **`lcd_redwolf`/`cam_flip180` 是 NVS 字段**：屏幕颠倒直接注入 `lcd_redwolf=1` 免重编（但只对 F-1a 之后的固件有效；旧固件是编译期 `CONFIG_OV5640_LCD_BOARD_VARIANT_REDWOLF`）。

### 自建小智（3 条）
14. **manager token 12h 过期，SM2 自动登录已被验证码封死**：`manager_client._login()` 现直接抛错。刷新 = SSH 隧道 `127.0.0.1:8002` → **前端在根路径**（`/xiaozhi/` 是 API 前缀，打开会 401）→ Safari 开发菜单控制台 `JSON.stringify(localStorage)` 取 token → 写 `manager_token.json`。
15. **manager API 路径无 `/api/v1` 前缀**：`GET/POST/PUT /agent/{id}`、`POST /device/manual-add {macAddress}`、`POST /device/bind/{agentId} {macAddress}`（路由从 `DeviceController.class` strings 挖出来的）。`POST /agent` 首轮会丢 `ttsVoiceId/ttsRate`，建完必 `PUT` 补。
16. **设备"请登录激活"= 未入册**：自建对未注册设备的引导语；`manual-add`+`bind` 后设备实敲 OTA 门即止。音色表 `ai_tts_voice`：`0001` 晓晓（柔和女声）/`0003` 晓伊 /`0004` 云健（男）/`0006` 云夏（少年音）。

### 调试方法（2 条）
17. **机身串口走 USB-JTAG**（`usbmodem`），不是 UART0——抓日志用 pyserial 直读，`idf.py monitor` 后台跑不了。backtrace 用 `xtensa-esp32s3-elf-addr2line -e build/*.elf` 符号化，比猜快 10 倍。
18. **中断性失败先看 boots 计数**：guardian 日志 `last=boot` 每 ~17s 一条 = 重启循环；`curl` 时通时断是重启窗口不是 mDNS 抖。

---

## 2. heizai 开号清单（照抄即可，预计 ~1.5h）

**前置**：heizai 脖子 `QS0JZC` + 机身 MAC 待读（上电后 ARP/identity 读）；租户 = `arthur139`（不迁）。

- [ ] **脖子**（若换新板）：照 §1.1-1.3 装配 → USB 首烧 RD60 HEAD → identity 注入（prefix `arthur139/heizai`、broker `arthur139_heizai_neck` 现成）→ `/api/status` 五外设 → `mount_height_m` 下发
- [ ] **broker**：`arthur139_heizai_neck`（10 行 neck ACL）+ `arthur139_heizai`（readwrite 树）均在，核对 ACL 行数即可，不用新建
- [ ] **guardian**：`households.yml` heizai 补 `mac` + `screen_size` + `mount_height_m` + `mcp_disabled`（按屏型）→ 重启 → `intent chain arthur139/heizai mode=LIVE`
- [ ] **KinCal**：`arthur139` 户已有；建 `anban42`/`anban58` 设备拿短码 → `api_key` hex32 直写 + 绑 `kincal_device_id` → guardian 户回填 `api_key`/`kincal_short_code`
- [ ] **机身**：ov5640 仓切 `sdkconfig.heizai` 变体（sed 回填四元组）→ USB-JTAG 刷 → identity 注入（prefix/ota_url 自建/neck 四件/lcd 方向）→ **确认不重启循环**（`2026121501+` 已含护栏）
- [ ] **自建小智**：刷 manager token → `POST /agent` 建"黑崽"（复制安安模型链，音色按人设定）→ `PUT` 补 TTS → `manual-add`+`bind` 机身 MAC → 语音验证
- [ ] **收尾**：`cmd/presence_on`（cooldown 10）→ `devices.json` 更新 → docs/48 §15 登记 → 三仓 commit/push

---

## 3. 两天时间线（备查）

| 日 | 事项 | 结果 |
|---|---|---|
| 12-14 | docs/100 P0 评审→双仓实施（固件 F-1~F-4 + guardian G-1~G-3） | 上线，greywolf/anan OTA |
| 12-14 | redwolf 脖子换板首烧 | 扩展板错位→归位；屏 CS/RST 对调；五外设全活 |
| 12-14 | 迁租户 `user01family`（KinCal+broker+guardian） | A2 前缀迁移，屏显链 `TJJVB8` 通，0.6m→desk |
| 12-15 | 机身合体（刷 F-1 固件 + 注入 + 自建 agent） | 17s 重启循环→pair_neck 根修 |
| 12-15 | 喇叭无声排查 | 旧固件 A/B 排除回归；接触不良，拆动后恢复 |
| 12-15 | TTS/摆放定稿 | 晓晓女声 rate 0；1.42m tall（anan 9 点 0.5m，临时位） |
