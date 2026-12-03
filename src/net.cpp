// net.cpp — WiFi (STA + SoftAP), web UI + setup + RF log, MQTT, OLED.
// WiFi/MQTT settings AND device IDs persist in NVS (Preferences).
#include "net.h"
#include "config.h"
#include "orcon.h"
#include "orcon_log.h"
#include "peers.h"
#include "ramses_radio.h"
#if defined(USE_CC1101_TX) || defined(RADIO_CC1101_ASYNC)
#include "cc1101_tx.h"
#endif
#include "web_page.h"
#include "house_img.h"

#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFiClient.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <Preferences.h>

namespace net {

static WebServer    server(80);
static WiFiClient   wifiClient;
static PubSubClient mqtt(wifiClient);
static Preferences  prefs;

#if !defined(NO_OLED)
#if !defined(PIN_OLED_RST)
#define PIN_OLED_RST U8X8_PIN_NONE
#endif
static U8G2_SSD1306_128X64_NONAME_F_HW_I2C
    oled(U8G2_R0, PIN_OLED_RST, PIN_OLED_SCL, PIN_OLED_SDA);
#endif

static bool     g_apMode    = false;
static bool     g_dirty     = true;
static uint32_t g_lastPub   = 0;
static uint32_t g_lastMqtt  = 0;
static uint32_t g_rebootAt  = 0;
static char     g_ip[24]    = "0.0.0.0";

static String   g_ssid, g_pass, g_mqttHost, g_mqttUser, g_mqttPass, g_mqttTopic;
static uint16_t g_mqttPort = MQTT_PORT;
static bool     g_maskIds   = true;   // mask device IDs in the UI (privacy, default on)
static bool     g_showFilter = true;  // show the filter row (some units never report it)

// Room temperatures for the airflow house: one Domoticz IDX per room, filled
// live from the broker's "domoticz/out" feed. Order matches the widget's pins.
static const char* const ROOM_KEYS[7] = {"attic","bed1","bath","bed2","kitchen","living","office"};
static uint32_t g_roomIdx[7]  = {0,0,0,0,0,0,0};   // 0 = unmapped
static float    g_roomTemp[7] = {0,0,0,0,0,0,0};
static uint32_t g_roomTs[7]   = {0,0,0,0,0,0,0};   // 0 = never received
static uint32_t g_domRx = 0;       // diag: number of domoticz/out messages seen
static uint32_t g_domLastIdx = 0;  // diag: last IDX seen on domoticz/out

// ---------------------------------------------------------------------------
// Persistent config (NVS): WiFi, MQTT host, device IDs
// ---------------------------------------------------------------------------
static void saveIds(uint8_t uc, uint32_t us, uint8_t fc, uint32_t fs);  // fwd

static void loadConfig() {
    prefs.begin("orcon", true);
    g_ssid     = prefs.getString("ssid", WIFI_SSID);
    g_pass     = prefs.getString("pass", WIFI_PASSWORD);
    g_mqttHost  = prefs.getString("mqtt", MQTT_HOST);
    g_mqttPort  = prefs.getUShort("mqport", MQTT_PORT);
    g_mqttUser  = prefs.getString("mquser", MQTT_USER);
    g_mqttPass  = prefs.getString("mqpass", MQTT_PASS);
    g_mqttTopic = prefs.getString("mqtopic", MQTT_BASE_TOPIC);
    uint8_t  uc = prefs.getUInt("uc", DEV_US_CLASS);
    uint32_t us = prefs.getUInt("us", 0);        // 0 => never stored -> generate a unique one
    uint8_t  fc = prefs.getUInt("fc", DEV_FAN_CLASS);
    uint32_t fs = prefs.getUInt("fs", DEV_FAN_SERIAL);
    int16_t fsv[7]; char key[4];
    for (int i = 0; i < 7; i++) { snprintf(key, sizeof(key), "f%d", i); fsv[i] = (int16_t)prefs.getInt(key, -1); }
    int16_t bpv = (int16_t)prefs.getInt("bp", -1);
    bool     ar = prefs.getBool("ar", false);
    bool     pl = prefs.getBool("pl", false);
    g_maskIds    = prefs.getBool("mask", true);
    g_showFilter = prefs.getBool("fltr", true);
    for (int i = 0; i < 7; i++) { char rk[4]; snprintf(rk, sizeof(rk), "r%d", i); g_roomIdx[i] = prefs.getUInt(rk, 0); }
    prefs.end();
    bool freshId = (us == 0);
    if (freshId) {                               // first boot: a unique serial from the chip ID
        us = (uint32_t)(ESP.getEfuseMac() & 0x3FFFFUL);   // 18-bit RAMSES serial space
        if (us == 0) us = 1;
        saveIds(uc, us, fc, fs);                 // lock the generated identity into NVS
    }
    orcon::setIds(uc, us, fc, fs);               // apply stored / generated identities
    for (int i = 0; i < 7; i++) orcon::setFanSaved(i, fsv[i]);
    orcon::setBypassSaved(bpv);
    orcon::setAutoRestore(ar);
    orcon::setPassiveLearn(pl);
}
static void saveKeeper() {
    prefs.begin("orcon", false);
    char key[4];
    for (int i = 0; i < 7; i++) { snprintf(key, sizeof(key), "f%d", i); prefs.putInt(key, orcon::fanSaved(i)); }
    prefs.putInt("bp", orcon::bypassSaved());
    prefs.putBool("ar", orcon::autoRestore());
    prefs.end();
}
// Absent fields are kept. Blank text is kept too, except the MQTT user:
// clearing it means "connect without login".
static void saveNetConfig(JsonDocument& d) {
    prefs.begin("orcon", false);
    auto putText = [&](const char* field, const char* key) {
        const char* v = d[field] | "";
        if (*v) prefs.putString(key, v);
    };
    putText("ssid", "ssid");
    putText("pass", "pass");
    putText("mqtt", "mqtt");
    putText("mqtt_pass", "mqpass");
    putText("mqtt_topic", "mqtopic");
    if (!d["mqtt_user"].isNull()) prefs.putString("mquser", d["mqtt_user"] | "");
    uint16_t port = d["mqtt_port"] | 0;
    if (port) prefs.putUShort("mqport", port);
    prefs.end();
}
static void saveIds(uint8_t uc, uint32_t us, uint8_t fc, uint32_t fs) {
    prefs.begin("orcon", false);
    prefs.putUInt("uc", uc); prefs.putUInt("us", us);
    prefs.putUInt("fc", fc); prefs.putUInt("fs", fs);
    prefs.end();
}
// Only the ids are persisted (rarely changes); last messages stay in RAM.
static void savePeers() {
    uint32_t raw[peers::CAP];
    size_t n = peers::count();
    for (size_t i = 0; i < n; i++) raw[i] = peers::at(i).id.raw();
    prefs.begin("orcon", false);
    prefs.putBytes("peers", raw, n * sizeof(uint32_t));
    prefs.end();
    peers::clearDirty();
}
static void loadPeers() {
    uint32_t raw[peers::CAP];
    prefs.begin("orcon", true);
    size_t bytes = prefs.isKey("peers") ? prefs.getBytes("peers", raw, sizeof(raw)) : 0;
    prefs.end();
    peers::restore(raw, bytes / sizeof(uint32_t), DEV_FAN_CLASS);
}
static void forgetPeers() {
    peers::restore(nullptr, 0, DEV_FAN_CLASS);
    savePeers();
}

static void idStr(const ramses::DeviceId& d, char* out, size_t cap) {
    snprintf(out, cap, "%02u:%06lu", d.cls, (unsigned long)d.serial);
}

// ---------------------------------------------------------------------------
// State -> JSON
// ---------------------------------------------------------------------------
// Unreceived readings are left out of the JSON entirely: the HA templates render
// nothing for a missing key, and HA ignores empty output, keeping its last value.
template <typename T>
static void putReading(JsonDocument& d, const char* key, const orcon::State& s, orcon::Reading r, T value) {
    if (s.has(r)) d[key] = value;
}
static void putTemp(JsonDocument& d, const char* key, float value) {
    if (!isnan(value)) d[key] = value;
}

static void buildStateJson(char* out, size_t cap) {
    using orcon::Reading;
    const orcon::State& s = orcon::state();
    JsonDocument d;
    if (s.mode != orcon::Mode::Unknown) d["mode"] = orcon::modeName(s.mode);
    putReading(d, "supply",   s, Reading::Supply,   s.supplyPct);
    putReading(d, "exhaust",  s, Reading::Exhaust,  s.exhaustPct);
    putTemp(d, "t_indoor",  s.tempIndoor);
    putTemp(d, "t_outdoor", s.tempOutdoor);
    putTemp(d, "t_supply",  s.tempSupply);
    putTemp(d, "t_exhaust", s.tempExhaust);
    putReading(d, "humidity", s, Reading::Humidity, s.humidity);
    putReading(d, "co2",      s, Reading::Co2,      s.co2);
    putReading(d, "demand",   s, Reading::Demand,   s.demand);
    putReading(d, "bypass",   s, Reading::Bypass,   s.bypassOpen);
    putReading(d, "filter",   s, Reading::Filter,   s.filterRemaining);
    putReading(d, "fault",    s, Reading::Fault,    s.fault);
    d["fan_known"] = s.fanKnown;
    const char* ps = "idle";
    switch (orcon::pairState()) {
        case orcon::PairState::Searching: ps = "searching"; break;
        case orcon::PairState::Paired:    ps = "paired";    break;
        case orcon::PairState::Timeout:   ps = "timeout";   break;
        default: break;
    }
    d["pair"]      = ps;
    d["pair_left"] = (uint32_t)(orcon::pairWindowLeftMs() / 1000);
    d["plearn"]    = orcon::passiveLearn();
    d["mask_ids"]  = g_maskIds;
    d["show_filter"] = g_showFilter;
    char uid[16], fid[16];
    idStr(orcon::ids().us,  uid, sizeof(uid));
    idStr(orcon::ids().fan, fid, sizeof(fid));
    d["us_id"]     = uid;
    d["fan_id"]    = fid;
    if (s.rxCount) d["rssi"] = (int)radio::lastRssi();
    d["rx_backlog_max"] = radio::rxMaxBacklog();
    d["rx_overflows"]   = radio::rxOverflows();
    d["heap_free"]      = ESP.getFreeHeap();
    d["heap_min"]       = ESP.getMinFreeHeap();
    d["uptime_s"]       = millis() / 1000;
    d["rx_bad_frames"]  = ramses::badFrameCount();
    d["radio"]     = radio::name();
    d["online"]    = (millis() - s.lastRxMs) < 600000UL && s.lastRxMs != 0;
    d["mqtt_host"] = g_mqttHost;
    d["mqtt_connected"] = mqttConnected();
    d["cmd_mode"]  = orcon::modeName(s.cmdMode);
    d["selftest"]  = s.selftest;
    d["fan_age"]   = s.lastFanMs ? (int)((millis() - s.lastFanMs) / 1000) : -1;
    d["tx_ack"]    = s.txAckMs && (millis() - s.txAckMs) < 15000;
    d["autorestore"] = orcon::autoRestore();
    d["rx_n"]      = s.rxCount;
    d["tx_n"]      = s.txCount;
    d["raw31da"]   = s.raw31DA;
    d["raw31da_age"] = s.raw31DAms ? (int)((millis() - s.raw31DAms) / 1000) : -1;
    d["last_rx"]   = s.lastRx;
    d["last_tx"]   = s.lastTx;
    JsonArray sv = d["saved"].to<JsonArray>();
    for (int i = 0; i < 7; i++) sv.add(orcon::fanSaved(i));
    d["byp_saved"] = orcon::bypassSaved();
    JsonObject rooms = d["rooms"].to<JsonObject>();        // live room temps (Domoticz IDX)
    for (int i = 0; i < 7; i++)
        if (g_roomIdx[i] && g_roomTs[i] && (millis() - g_roomTs[i]) < 3600000UL)
            rooms[ROOM_KEYS[i]] = g_roomTemp[i];
    JsonArray ridx = d["room_idx"].to<JsonArray>();         // configured IDX (for the settings form)
    for (int i = 0; i < 7; i++) ridx.add(g_roomIdx[i]);
    d["dom_rx"]   = g_domRx;                                 // diag: domoticz/out message count
    d["dom_last"] = g_domLastIdx;
#if defined(USE_CC1101_TX) || defined(RADIO_CC1101_ASYNC)
    d["cc1101"]    = cc1101tx::version();
    d["urx"]       = cc1101tx::uartBytes();   // bytes seen on the GDO2 RX line (diag)
#endif
    serializeJson(d, out, cap);
}

// ---------------------------------------------------------------------------
// Command handling (web POST + MQTT)
// ---------------------------------------------------------------------------
static void applyCommand(JsonDocument& d) {
    if (!d["mode"].isNull()) {
        orcon::Mode m = orcon::modeFromName(d["mode"] | "");
        if (m != orcon::Mode::Unknown) orcon::setMode(m);
    }
    if (!d["timer"].isNull())  orcon::setTimer((uint16_t)(d["timer"] | 0));
    if (!d["pair"].isNull())   orcon::startPairing();      // open the bind window
    if (!d["plearn"].isNull()) {                            // advanced auto-learn toggle
        bool on = (int)(d["plearn"] | 0) != 0;
        orcon::setPassiveLearn(on);
        prefs.begin("orcon", false); prefs.putBool("pl", on); prefs.end();
    }
    if (!d["maskids"].isNull()) {                           // privacy: mask device IDs in the UI
        g_maskIds = (int)(d["maskids"] | 0) != 0;
        prefs.begin("orcon", false); prefs.putBool("mask", g_maskIds); prefs.end();
    }
    if (!d["showfilter"].isNull()) {                        // show/hide the filter row
        g_showFilter = (int)(d["showfilter"] | 0) != 0;
        prefs.begin("orcon", false); prefs.putBool("fltr", g_showFilter); prefs.end();
    }
    if (!d["roomidx"].isNull()) {                          // Domoticz IDX per airflow room
        JsonArray a = d["roomidx"].as<JsonArray>();
        prefs.begin("orcon", false);
        for (int i = 0; i < 7; i++) {
            if (i < (int)a.size()) g_roomIdx[i] = (uint32_t)(a[i] | 0);
            char rk[4]; snprintf(rk, sizeof(rk), "r%d", i); prefs.putUInt(rk, g_roomIdx[i]);
        }
        prefs.end();
    }
    if (!d["selftest"].isNull()) orcon::setSelftest((int)(d["selftest"] | 0) != 0);
    if (!d["connect"].isNull())  orcon::sendConnect();
    if (!d["status"].isNull())   orcon::requestStatus();
    if (!d["bypass"].isNull()) {
        const char* b = d["bypass"] | "";
        uint8_t v = 0xFF;
        if (!strcmp(b, "open")) v = 0xC8; else if (!strcmp(b, "close")) v = 0x00;
        orcon::setBypass(v);
        orcon::setBypassSaved(v); saveKeeper();          // keep across power loss
    }
    if (!d["ac_mode"].isNull()) {
        const char* a = d["ac_mode"] | "";
        uint8_t w = 0;
        if (!strcmp(a, "exhaust")) w = 1; else if (!strcmp(a, "supply")) w = 2;
        orcon::setAcMode(w); saveKeeper();
    }
    if (!d["ac_sup"].isNull() || !d["ac_exh"].isNull()) {
        uint8_t sup = (uint8_t)(d["ac_sup"] | 50);
        uint8_t exh = (uint8_t)(d["ac_exh"] | 50);
        bool    byp = (int)(d["ac_byp"] | 1) != 0;
        orcon::setAcCustom(sup, exh, byp); saveKeeper();
    }
    if (!d["autorestore"].isNull()) { orcon::setAutoRestore((int)(d["autorestore"] | 0) != 0); saveKeeper(); }
    if (!d["reapply"].isNull())      orcon::reapplySaved();
    if (!d["forget"].isNull())     { for (int i = 0; i < 7; i++) orcon::setFanSaved(i, -1); orcon::setBypassSaved(-1); saveKeeper(); }
    if (!d["forget_peers"].isNull()) forgetPeers();
    if (!d["reboot"].isNull()) g_rebootAt = millis() + 1000;
    if (!d["rx_bw"].isNull()) radio::setRxTuning(d["rx_bw"] | RF_RXBW_KHZ, (d["rx_lna"] | 0) != 0);
    if (!d["raw_code"].isNull()) {
        const char* tn = d["raw_type"] | "I";
        uint8_t ty = 0;
        if (!strcmp(tn, "RQ")) ty = 1; else if (!strcmp(tn, "RP")) ty = 2;
        else if (!strcmp(tn, "W")) ty = 3;
        uint16_t code = (uint16_t)strtol(d["raw_code"] | "0000", nullptr, 16);
        uint8_t pl[64]; uint8_t n = 0;
        const char* h = d["raw_pl"] | "";
        while (h[0] && h[1] && n < 64) {
            char b[3] = { h[0], h[1], 0 };
            pl[n++] = (uint8_t)strtol(b, nullptr, 16);
            h += 2; while (*h == ' ') h++;
        }
        orcon::sendRaw(ty, code, pl, n);
    }
    g_dirty = true;
}

// ---------------------------------------------------------------------------
// HTTP handlers
// ---------------------------------------------------------------------------
static void handleRoot()  { server.send_P(200, "text/html", INDEX_HTML); }
static void handleWifi()  { server.send_P(200, "text/html", SETUP_HTML); }
static void handleLogPg() { server.send_P(200, "text/html", LOG_HTML);  }
static void handleRamsesJs() { server.send_P(200, "application/javascript", RAMSES_JS); }
static void handleWidget() { server.send_P(200, "text/html", WIDGET_HTML); }
static void handleFlow()   { server.send_P(200, "text/html", FLOW_HTML);   }
static void handleHouseImg() {
    server.sendHeader("Cache-Control", "max-age=86400");
    server.send_P(200, "image/webp", (PGM_P)HOUSE_JPG, HOUSE_JPG_LEN);
}
static void handleDebug()  { server.send_P(200, "text/html", DEBUG_HTML);  }
static void handleUpdatePage() { server.send_P(200, "text/html", UPDATE_HTML); }
// Update keeps its state across requests: an upload that dropped mid-way leaves it
// "running", and the next begin() then silently appends to the stale image.
static bool g_updateFinished = false;

static void handleUpdateUpload() {
    HTTPUpload& up = server.upload();
    switch (up.status) {
        case UPLOAD_FILE_START:
            g_updateFinished = false;
            if (Update.isRunning()) Update.abort();
            Update.begin(UPDATE_SIZE_UNKNOWN);
            break;
        case UPLOAD_FILE_WRITE:
            if (Update.isRunning()) Update.write(up.buf, up.currentSize);
            break;
        case UPLOAD_FILE_END:
            g_updateFinished = Update.end(true);
            break;
        case UPLOAD_FILE_ABORTED:
            if (Update.isRunning()) Update.abort();
            break;
    }
}
static void handleUpdateDone() {
    bool ok = g_updateFinished;
    g_updateFinished = false;
    JsonDocument d;
    d["ok"] = ok ? 1 : 0;
    if (!ok) d["err"] = Update.hasError() ? Update.errorString() : "no complete firmware received";
    String body; serializeJson(d, body);
    server.sendHeader("Connection", "close");
    server.send(ok ? 200 : 500, "application/json", body);
    if (ok) g_rebootAt = millis() + 1500;   // reboot into the new firmware
}

static void handleState() {
    char buf[1400]; buildStateJson(buf, sizeof(buf));
    server.send(200, "application/json", buf);
}

// GET /api/peers -> { peers:[{id,age,r,n,s,co2?,dem?,mode?,rh?}] }  age in s, -1 = not heard since boot
static void handlePeers() {
    JsonDocument d;
    JsonArray a = d["peers"].to<JsonArray>();
    uint32_t now = millis();
    for (size_t i = 0; i < peers::count(); i++) {
        const peers::Peer& p = peers::at(i);
        char id[16]; idStr(p.id, id, sizeof(id));
        JsonObject o = a.add<JsonObject>();
        o["id"]  = id;
        o["age"] = p.heardMs ? (long)((now - p.heardMs) / 1000) : -1L;
        if (p.heardMs) o["r"] = p.rssi;
        o["n"]   = p.count;
        o["s"]   = p.last;
        if (p.co2 >= 0)      o["co2"]  = p.co2;
        if (p.demand >= 0)   o["dem"]  = p.demand / 2.0;
        if (p.requested >= 0) o["req"] = p.requested / 2.0;
        if (p.mode >= 0)     o["mode"] = orcon::modeName((orcon::Mode)p.mode);
        if (p.humidity >= 0) o["rh"]   = p.humidity;
    }
    String out; serializeJson(d, out);
    server.send(200, "application/json", out);
}
static void handleNetCfg() {   // prefills the setup page; never returns passwords
    JsonDocument d;
    d["ssid"] = g_ssid;
    d["mqtt"] = g_mqttHost;
    d["mqtt_port"]  = g_mqttPort;
    d["mqtt_user"]  = g_mqttUser;
    d["mqtt_pass_set"] = g_mqttPass.length() > 0;
    d["mqtt_topic"] = g_mqttTopic;
    d["mqtt_connected"] = mqttConnected();
    char buf[384]; serializeJson(d, buf, sizeof(buf));
    server.send(200, "application/json", buf);
}
static void handleCmd() {
    JsonDocument d;
    if (deserializeJson(d, server.arg("plain"))) {
        server.send(400, "application/json", "{\"err\":\"bad json\"}"); return;
    }
    applyCommand(d);
    server.send(200, "application/json", "{\"ok\":1}");
}

// GET /api/log -> { log:[...] }
static void handleLog() {
    static char buf[12288];
    size_t n = snprintf(buf, sizeof(buf), "{\"log\":");
    n += rlog::toJson(buf + n, sizeof(buf) - n);
    snprintf(buf + n, sizeof(buf) - n, "}");
    server.send(200, "application/json", buf);
}

// POST /api/ids {us_class,us_serial,fan_class,fan_serial}
static void handleIds() {
    JsonDocument d;
    if (deserializeJson(d, server.arg("plain"))) {
        server.send(400, "application/json", "{\"err\":\"bad json\"}"); return;
    }
    uint8_t  uc = (uint8_t)(d["us_class"]  | (int)DEV_US_CLASS);
    uint32_t us = (uint32_t)(d["us_serial"] | 0);
    uint8_t  fc = (uint8_t)(d["fan_class"] | (int)DEV_FAN_CLASS);
    uint32_t fs = (uint32_t)(d["fan_serial"]| 0);
    if (!(orcon::ids().fan == ramses::DeviceId(fc, fs))) forgetPeers();   // they talked to the old fan
    saveIds(uc, us, fc, fs);
    orcon::setIds(uc, us, fc, fs);
    g_dirty = true;
    server.send(200, "application/json", "{\"ok\":1}");
}

// GET /api/scan
static void handleScan() {
    int n = WiFi.scanNetworks();
    JsonDocument d;
    JsonArray a = d.to<JsonArray>();
    for (int i = 0; i < n && i < 30; i++) {
        JsonObject o = a.add<JsonObject>();
        o["ssid"] = WiFi.SSID(i);
        o["rssi"] = WiFi.RSSI(i);
        o["lock"] = (WiFi.encryptionType(i) != WIFI_AUTH_OPEN);
    }
    String out; serializeJson(d, out);
    server.send(200, "application/json", out);
    WiFi.scanDelete();
}

// POST /api/wifi {ssid,pass,mqtt,mqtt_port,mqtt_user,mqtt_pass,mqtt_topic} -> save + reboot
static void handleWifiSave() {
    JsonDocument d;
    if (deserializeJson(d, server.arg("plain"))) {
        server.send(400, "application/json", "{\"err\":\"bad json\"}"); return;
    }
    saveNetConfig(d);
    server.send(200, "application/json", "{\"ok\":1}");
    g_rebootAt = millis() + 1200;
}

// ---------------------------------------------------------------------------
// MQTT
// ---------------------------------------------------------------------------
// Cheap IDX scan so the high-volume domoticz/out feed doesn't get a full JSON
// parse per message (that starves the timing-sensitive RAMSES RX).
static uint32_t quickIdx(const byte* p, unsigned int len) {
    for (unsigned int i = 0; i + 4 < len; i++) {
        if (p[i]=='i' && p[i+1]=='d' && p[i+2]=='x') {
            unsigned int j = i + 3;
            while (j < len && (p[j]==' '||p[j]=='"'||p[j]==':')) j++;
            uint32_t v = 0; bool any = false;
            while (j < len && p[j]>='0' && p[j]<='9') { v = v*10 + (p[j]-'0'); j++; any = true; }
            if (any) return v;
        }
    }
    return 0;
}
static void mqttCallback(char* topic, byte* payload, unsigned int len) {
    if (topic && !strcmp(topic, "domoticz/out")) {         // high-volume feed: filter cheaply first
        g_domRx++;
        uint32_t idx = quickIdx(payload, len);
        if (!idx) return;
        g_domLastIdx = idx;
        int slot = -1;
        for (int i = 0; i < 7; i++) if (g_roomIdx[i] == idx) { slot = i; break; }
        if (slot < 0) return;                              // not one of our rooms -> skip the parse
        JsonDocument d;
        if (deserializeJson(d, payload, len)) return;
        // temp is in "Temp" (weather stations) or "svalue1" (plain Temp / Temp+Hum); "svalue" last
        float t;
        if      (!d["Temp"].isNull())    t = d["Temp"].as<float>();
        else if (!d["svalue1"].isNull()) t = (float)atof(d["svalue1"] | "0");
        else                             t = (float)atof(d["svalue"]  | "0");
        g_roomTemp[slot] = t; g_roomTs[slot] = millis();
        return;
    }
    JsonDocument d;                                        // command topic (small, low volume)
    if (deserializeJson(d, payload, len)) return;
    applyCommand(d);
}
#if MQTT_ENABLED
static String mqttTopic(const char* leaf) { return g_mqttTopic + "/" + leaf; }

// ---- Home Assistant MQTT auto-discovery (Domoticz reads the same format) ----
static void addDev(JsonDocument& d) {
    JsonObject dev = d["dev"].to<JsonObject>();
    dev["ids"].to<JsonArray>().add("orcon15rf");
    dev["name"] = "Orcon 15RF";
    dev["mf"]   = "Orcon (DIY)";
    dev["mdl"]  = "HRC400 15RF";
}
static void pubCfg(const char* comp, const char* oid, JsonDocument& d) {
    char buf[640]; size_t n = serializeJson(d, buf, sizeof(buf));
    char topic[100];
    snprintf(topic, sizeof(topic), "homeassistant/%s/orcon15rf/%s/config", comp, oid);
    mqtt.publish(topic, (const uint8_t*)buf, n, true);
}
// HA entity categories: read-only entities may only be DIAGNOSTIC; CONFIG is for controls.
static const char* const DIAGNOSTIC = "diagnostic";
static const char* const CONFIG     = "config";

// Renders nothing when the key is absent, so HA keeps the entity's last value.
static String valueTemplateIfPresent(const char* key) {
    return String("{% if value_json.") + key + " is defined %}{{ value_json." + key + " }}{% endif %}";
}

static void pubSensor(const char* oid, const char* name, const char* key,
                      const char* unit, const char* dcla, const char* category = nullptr) {
    JsonDocument d;
    d["name"]    = name;
    d["uniq_id"] = String("orcon_") + oid;
    d["stat_t"]  = mqttTopic("state");
    d["val_tpl"] = valueTemplateIfPresent(key);
    if (unit && *unit) d["unit_of_meas"] = unit;
    if (dcla && *dcla) d["dev_cla"]      = dcla;
    if (category)      d["ent_cat"]      = category;
    addDev(d);
    pubCfg("sensor", oid, d);
}
static void pubBinary(const char* oid, const char* name, const char* tpl, const char* dcla,
                      const char* category = nullptr) {
    JsonDocument d;
    d["name"]    = name;
    d["uniq_id"] = String("orcon_") + oid;
    d["stat_t"]  = mqttTopic("state");
    d["val_tpl"] = tpl;
    d["pl_on"]   = "ON";
    d["pl_off"]  = "OFF";
    if (dcla && *dcla) d["dev_cla"] = dcla;
    if (category)      d["ent_cat"] = category;
    addDev(d);
    pubCfg("binary_sensor", oid, d);
}
static void pubSelect(const char* oid, const char* name, const char* valTpl,
                      const char* cmdTpl, const char** opts, int nopts,
                      const char* category = nullptr) {
    JsonDocument d;
    d["name"]    = name;
    d["uniq_id"] = String("orcon_") + oid;
    d["stat_t"]  = mqttTopic("state");
    d["val_tpl"] = valTpl;
    d["cmd_t"]   = mqttTopic("cmd");
    d["cmd_tpl"] = cmdTpl;
    JsonArray o = d["options"].to<JsonArray>();
    for (int i = 0; i < nopts; i++) o.add(opts[i]);
    if (category) d["ent_cat"] = category;
    addDev(d);
    pubCfg("select", oid, d);
}
static void publishDiscovery() {
    pubSensor("t_indoor",  "Indoor temperature",  "t_indoor",  "\xC2\xB0""C", "temperature");
    pubSensor("t_outdoor", "Outdoor temperature", "t_outdoor", "\xC2\xB0""C", "temperature");
    pubSensor("t_supply",  "Supply temperature",  "t_supply",  "\xC2\xB0""C", "temperature", DIAGNOSTIC);
    pubSensor("t_exhaust", "Exhaust temperature", "t_exhaust", "\xC2\xB0""C", "temperature", DIAGNOSTIC);
    pubSensor("humidity",  "Humidity",            "humidity",  "%",   "humidity");
    pubSensor("co2",       "CO2",                 "co2",       "ppm", "carbon_dioxide");
    pubSensor("supply",    "Supply fan",          "supply",    "%",   "", DIAGNOSTIC);
    pubSensor("exhaust",   "Exhaust fan",         "exhaust",   "%",   "", DIAGNOSTIC);
    pubSensor("filter",    "Filter remaining",    "filter",    "%",   "", DIAGNOSTIC);
    pubSensor("rssi",      "RF signal",           "rssi",      "dBm", "signal_strength", DIAGNOSTIC);
    pubBinary("bypass", "Bypass open",
              "{% if value_json.bypass is defined %}{{ 'ON' if value_json.bypass else 'OFF' }}{% endif %}", "opening", DIAGNOSTIC);
    pubBinary("fault",  "Fault",
              "{% if value_json.fault is defined %}{{ 'ON' if value_json.fault else 'OFF' }}{% endif %}", "problem", DIAGNOSTIC);
    static const char* MODES[] = {"away","auto","low","medium","high","boost"};
    pubSelect("mode", "Mode", "{% if value_json.mode is defined %}{{ value_json.mode }}{% endif %}",
              "{\"mode\":\"{{ value }}\"}", MODES, 6);
    static const char* BYP[] = {"open","auto","close"};
    pubSelect("bypass_set", "Bypass control",
              "{% if value_json.bypass is defined %}{{ 'open' if value_json.bypass else 'close' }}{% endif %}",
              "{\"bypass\":\"{{ value }}\"}", BYP, 3, CONFIG);
}

// ---- Household peers (remotes, CO2 sensors) as their own HA devices --------
enum : uint8_t { PEER_CO2 = 1, PEER_RH = 2, PEER_DEMAND = 4, PEER_MODE = 8, PEER_RSSI = 16, PEER_REQUESTED = 32 };

struct PeerMqtt { uint32_t id = 0; uint32_t count = 0; uint8_t announced = 0; };
static PeerMqtt g_peerMqtt[peers::CAP];

static uint8_t peerReadings(const peers::Peer& p) {
    uint8_t m = PEER_RSSI;
    if (p.co2 >= 0)      m |= PEER_CO2;
    if (p.humidity >= 0) m |= PEER_RH;
    if (p.demand >= 0)   m |= PEER_DEMAND;
    if (p.requested >= 0) m |= PEER_REQUESTED;
    if (p.mode >= 0)     m |= PEER_MODE;
    return m;
}

static const char* peerKind(const peers::Peer& p) {
    switch (p.id.cls) {
        case 29: return "Remote";
        case 37: return "CO2 sensor";
        default: return "Device";
    }
}

static String peerKey(const peers::Peer& p) {
    char k[16]; snprintf(k, sizeof(k), "%02u_%06lu", p.id.cls, (unsigned long)p.id.serial);
    return String(k);
}

static void pubPeerSensor(const peers::Peer& p, const char* key, const char* name,
                          const char* unit, const char* dcla, const char* category = nullptr) {
    String oid = "peer_" + peerKey(p) + "_" + key;
    JsonDocument d;
    d["name"]    = name;
    d["uniq_id"] = "orcon_" + oid;
    d["stat_t"]  = mqttTopic(("peers/" + peerKey(p)).c_str());
    d["val_tpl"] = valueTemplateIfPresent(key);
    if (unit && *unit) d["unit_of_meas"] = unit;
    if (dcla && *dcla) d["dev_cla"]      = dcla;
    if (category)      d["ent_cat"]      = category;
    JsonObject dev = d["dev"].to<JsonObject>();
    dev["ids"].to<JsonArray>().add("orcon15rf_" + peerKey(p));
    dev["name"] = String("Orcon ") + peerKind(p);
    dev["mf"]   = "Orcon";
    dev["mdl"]  = peerKind(p);
    dev["via_device"] = "orcon15rf";
    pubCfg("sensor", oid.c_str(), d);
}

static void announcePeer(const peers::Peer& p, uint8_t readings) {
    if (readings & PEER_CO2)    pubPeerSensor(p, "co2",    "CO2",                "ppm", "carbon_dioxide");
    if (readings & PEER_RH)     pubPeerSensor(p, "rh",     "Humidity",           "%",   "humidity");
    if (readings & PEER_DEMAND) pubPeerSensor(p, "demand", "Ventilation demand", "%",   "");
    if (readings & PEER_REQUESTED) pubPeerSensor(p, "requested", "Requested speed", "%", "");
    if (readings & PEER_MODE)   pubPeerSensor(p, "mode",   "Requested mode",     "",    "");
    if (readings & PEER_RSSI)   pubPeerSensor(p, "rssi",   "RF signal",          "dBm", "signal_strength", DIAGNOSTIC);
}

static void publishPeerState(const peers::Peer& p) {
    JsonDocument d;
    if (p.co2 >= 0)      d["co2"]    = p.co2;
    if (p.humidity >= 0) d["rh"]     = p.humidity;
    if (p.demand >= 0)   d["demand"] = p.demand / 2.0;
    if (p.requested >= 0) d["requested"] = p.requested / 2.0;
    if (p.mode >= 0)     d["mode"]   = orcon::modeName((orcon::Mode)p.mode);
    d["rssi"] = p.rssi;
    char buf[160]; size_t n = serializeJson(d, buf, sizeof(buf));
    mqtt.publish(mqttTopic(("peers/" + peerKey(p)).c_str()).c_str(), (const uint8_t*)buf, n, true);
}

// Sends a peer's discovery once per reading kind and its state whenever it was heard again.
static void publishPeers() {
    for (size_t i = 0; i < peers::count(); i++) {
        const peers::Peer& p = peers::at(i);
        PeerMqtt& m = g_peerMqtt[i];
        if (m.id != p.id.raw()) { m = PeerMqtt(); m.id = p.id.raw(); }
        if (!p.heardMs || p.count == m.count) continue;
        uint8_t fresh = peerReadings(p) & ~m.announced;
        if (fresh) { announcePeer(p, fresh); m.announced |= fresh; }
        publishPeerState(p);
        m.count = p.count;
    }
}

static void republishPeersOnConnect() {
    for (PeerMqtt& m : g_peerMqtt) m = PeerMqtt();
}
#endif

static void mqttReconnect() {
#if MQTT_ENABLED
    if (mqtt.connected() || g_apMode) return;
    // Back off when the broker is unreachable so a blocking connect() doesn't
    // repeatedly stall the loop and starve the radio RX. Grows 5s -> 5min.
    static uint32_t backoff = 5000;
    if (millis() - g_lastMqtt < backoff) return;
    g_lastMqtt = millis();
    String cid = "orcon15rf-" + String((uint32_t)ESP.getEfuseMac(), HEX);
    bool ok = g_mqttUser.length()
        ? mqtt.connect(cid.c_str(), g_mqttUser.c_str(), g_mqttPass.c_str())
        : mqtt.connect(cid.c_str());
    if (ok) { mqtt.subscribe(mqttTopic("cmd").c_str()); mqtt.subscribe("domoticz/out"); publishDiscovery(); republishPeersOnConnect(); g_dirty = true; backoff = 5000; }
    else    { backoff = backoff < 300000 ? backoff * 2 : 300000; }
#endif
}

// ---------------------------------------------------------------------------
// OLED
// ---------------------------------------------------------------------------
#if defined(NO_OLED)
static void oledInit() {}
static void oledDraw() {}
#else
static void oledInit() {
#if defined(PIN_VEXT)
    pinMode(PIN_VEXT, OUTPUT); digitalWrite(PIN_VEXT, LOW);
#endif
    oled.begin();
    oled.setFont(u8g2_font_6x12_tf);
}
static void oledDraw() {
    const orcon::State& s = orcon::state();
    char l1[24], l2[24], l3[24], l4[24];
    const char* chip = radio::name();
    snprintf(l1, sizeof(l1), "Orcon 15RF  %.*s", (int)strcspn(chip, " "), chip);
    if (s.selftest)
        snprintf(l2, sizeof(l2), "TST cmd:%s fan:%s",
                 orcon::modeName(s.cmdMode), orcon::modeName(s.mode));
    else
        snprintf(l2, sizeof(l2), "Mode: %s", orcon::modeName(s.mode));
    int fage = s.lastFanMs ? (int)((millis() - s.lastFanMs) / 1000) : -1;
    if (s.has(orcon::Reading::Co2)) snprintf(l3, sizeof(l3), "fan %ds  CO2 %u", fage, s.co2);
    else                            snprintf(l3, sizeof(l3), "fan %ds  CO2 --", fage);
    if (g_apMode)
        snprintf(l4, sizeof(l4), "AP %s", g_ip);
    else if (WiFi.status() != WL_CONNECTED)
        snprintf(l4, sizeof(l4), "WiFi connecting...");
    else
        snprintf(l4, sizeof(l4), "%s mq:%s", g_ip, mqttConnected() ? "ok" : "--");
    oled.clearBuffer();
    oled.drawStr(0, 11, l1); oled.drawStr(0, 26, l2);
    oled.drawStr(0, 41, l3); oled.drawStr(0, 56, l4);
    if (s.fault) oled.drawStr(122, 11, "!");
    oled.sendBuffer();
}
#endif

// ---------------------------------------------------------------------------
// WiFi
// ---------------------------------------------------------------------------
static const uint32_t WIFI_RETRY_MS = 30000;
static uint32_t g_lastStaRetry = 0;
static bool     g_otaStarted   = false;

static void startOta() {
    if (g_otaStarted) return;
    ArduinoOTA.setHostname("orcon15rf");
    ArduinoOTA.begin();
    g_otaStarted = true;
}

static void wifiConnect() {
    g_apMode = (g_ssid.length() == 0);
    if (!g_apMode) {
        WiFi.setHostname("orcon15rf");
        WiFi.mode(WIFI_STA);
        WiFi.setSleep(false);   // modem sleep stalls large HTTP uploads (firmware update over VPN)
        WiFi.setAutoReconnect(true);
        WiFi.begin(g_ssid.c_str(), g_pass.c_str());
        uint32_t t0 = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) { delay(250); oledDraw(); }
    }
    if (WiFi.status() == WL_CONNECTED) {
        g_apMode = false;
        snprintf(g_ip, sizeof(g_ip), "%s", WiFi.localIP().toString().c_str());
    } else {
        g_apMode = true;
        WiFi.mode(WIFI_AP_STA);
        WiFi.softAP(WIFI_AP_NAME, WIFI_AP_PASS);
        snprintf(g_ip, sizeof(g_ip), "%s", WiFi.softAPIP().toString().c_str());
        g_lastStaRetry = millis();
    }
}

// A slow router at boot must not strand us in the setup AP: keep retrying the
// stored network in the background, but leave the AP alone while someone is
// connected to it (a retry scan would hop its channel mid-configuration).
static void wifiMaintain() {
    if (!g_apMode) {
        if (WiFi.status() == WL_CONNECTED)
            snprintf(g_ip, sizeof(g_ip), "%s", WiFi.localIP().toString().c_str());
        return;
    }
    if (g_ssid.length() == 0) return;
    if (WiFi.status() == WL_CONNECTED) {
        WiFi.softAPdisconnect(true);
        g_apMode = false;
        snprintf(g_ip, sizeof(g_ip), "%s", WiFi.localIP().toString().c_str());
        startOta();
        g_dirty = true;
        return;
    }
    if (WiFi.softAPgetStationNum() > 0) return;
    if (millis() - g_lastStaRetry < WIFI_RETRY_MS) return;
    g_lastStaRetry = millis();
    WiFi.begin(g_ssid.c_str(), g_pass.c_str());
}

// ---------------------------------------------------------------------------
void begin() {
    loadConfig();          // also applies stored device IDs via orcon::setIds
    loadPeers();
    oledInit();
    wifiConnect();

    if (!g_apMode) startOta();          // OTA only makes sense on the home network

    server.on("/",          handleRoot);
    server.on("/wifi",      handleWifi);
    server.on("/log",       handleLogPg);
    server.on("/widget",    handleWidget);
    server.on("/widget.html", handleFlow);
    server.on("/flow",      handleFlow);
    server.on("/house.jpg", handleHouseImg);
    server.on("/debug",     handleDebug);
    server.on("/update",    HTTP_GET,  handleUpdatePage);
    server.on("/update",    HTTP_POST, handleUpdateDone, handleUpdateUpload);
    server.on("/api/state", handleState);
    server.on("/api/peers", handlePeers);
    server.on("/ramses.js", handleRamsesJs);
    server.on("/api/netcfg", handleNetCfg);
    server.on("/api/cmd",   HTTP_POST, handleCmd);
    server.on("/api/log",   handleLog);
    server.on("/api/ids",   HTTP_POST, handleIds);
    server.on("/api/scan",  handleScan);
    server.on("/api/wifi",  HTTP_POST, handleWifiSave);
    server.begin();

#if MQTT_ENABLED
    mqtt.setServer(g_mqttHost.c_str(), g_mqttPort);
    mqtt.setCallback(mqttCallback);
    mqtt.setBufferSize(1536);  // room for the full state JSON out + domoticz/out msgs in
    mqtt.setSocketTimeout(2);     // cap a blocking connect() at 2s (don't starve RX)
#endif
    oledDraw();
}

void notifyStateChanged() { g_dirty = true; }

// ---- accessors for the on-screen System page -------------------------------
const char* ipAddr()       { return g_ip; }
const char* ssidName()     { return g_apMode ? WIFI_AP_NAME : g_ssid.c_str(); }
bool        apMode()       { return g_apMode; }
const char* mqttHost()     { return g_mqttHost.c_str(); }
bool        mqttConnected() {
#if MQTT_ENABLED
    return mqtt.connected();
#else
    return false;
#endif
}

void publishState() {
    char buf[1400]; buildStateJson(buf, sizeof(buf));
#if MQTT_ENABLED
    if (mqtt.connected()) mqtt.publish(mqttTopic("state").c_str(), buf, true);
#endif
    oledDraw();
    g_dirty = false;
    g_lastPub = millis();
}

void loop() {
    if (g_rebootAt && millis() > g_rebootAt) ESP.restart();
    if (orcon::idsDirty()) {                  // pairing learned a fan -> persist it
        const orcon::Ids& id = orcon::ids();
        saveIds(id.us.cls, id.us.serial, id.fan.cls, id.fan.serial);
        orcon::clearIdsDirty();
        g_dirty = true;
    }
    if (peers::dirty()) savePeers();
    wifiMaintain();
    if (g_otaStarted) ArduinoOTA.handle();
    server.handleClient();
#if MQTT_ENABLED
    mqttReconnect();
    mqtt.loop();
    if (mqtt.connected()) publishPeers();
#endif
    if (g_dirty || millis() - g_lastPub > 5000) publishState();
}

} // namespace net
