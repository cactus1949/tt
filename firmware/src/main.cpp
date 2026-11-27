#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <ArduinoJson.h>

#include "config.h"
#include "hardware.h"
#include "smart_wake.h"
#include "oled_ui.h"
#include "serial_rpc.h"

SlotState       gSlots[6];
SystemConfig    gCfg;
KnownProfile    gProfiles[MAX_PROFILES];
uint8_t         gProfileCount = 0;
StationSchedule gSchedules[MAX_SCHEDULES];
uint8_t         gScheduleCount = 0;
String          gLogs[24];
uint8_t         gLogHead = 0;

HardwareCtrl    gHw;
SmartWakeEngine gWake;
OledUi          gOled;
SerialRpc       gSerialRpc;
WebServer       gServer(80);

void sendCorsHeaders() {
  gServer.sendHeader("Access-Control-Allow-Origin", "*");
  gServer.sendHeader("Access-Control-Allow-Headers", "Authorization, Content-Type");
  gServer.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
}

bool checkAuth() {
  sendCorsHeaders();
  if (gCfg.apiToken.length() == 0) return true;
  if (!gServer.hasHeader("Authorization")) {
    gServer.send(401, "application/json", "{\"error\":\"unauthorized\"}");
    return false;
  }
  String auth = gServer.header("Authorization");
  if (auth != "Bearer " + gCfg.apiToken) {
    gServer.send(403, "application/json", "{\"error\":\"forbidden\"}");
    return false;
  }
  return true;
}

void sendJsonDoc(int code, JsonDocument& doc) {
  sendCorsHeaders();
  String out;
  serializeJson(doc, out);
  gServer.send(code, "application/json", out);
}

void sendStatusJson() {
  JsonDocument doc;
  fillStatusJson(doc, gHw, gWake);
  sendJsonDoc(200, doc);
}

void onWakeYield() {
  gServer.handleClient();
  gSerialRpc.poll(gHw, gWake);
}

void setupNetwork() {
  // 始终开启 WIFI_AP_STA 双模：
  // 1) 手机随时可直连工作台热点 WifiRack-AP (192.168.4.1) 免路由访问 App；
  // 2) 若配置了办公室路由器 Wi-Fi，同时连入局域网支持 http://wifirack.local 与 NTP 校时！
  WiFi.mode(WIFI_AP_STA);
  if (gCfg.wifiSsid.length() > 0) {
    WiFi.begin(gCfg.wifiSsid.c_str(), gCfg.wifiPass.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(250);
  }
  if (WiFi.status() == WL_CONNECTED) {
    WiFi.softAP("WifiRack-AP", "12345678");
    pushLog("已连局域网 " + WiFi.localIP().toString() + " · 热点 WifiRack-AP (192.168.4.1) 就绪");
    gWake.syncNtpToRtc();
  } else {
    WiFi.softAP("WifiRack-Setup", "12345678");
    pushLog("已开启直连热点 WifiRack-Setup (192.168.4.1)");
  }
  MDNS.begin("wifirack");
}

String guessMimeType(const String& path) {
  if (path.endsWith(".html")) return "text/html; charset=utf-8";
  if (path.endsWith(".js")) return "application/javascript; charset=utf-8";
  if (path.endsWith(".css")) return "text/css; charset=utf-8";
  if (path.endsWith(".svg")) return "image/svg+xml";
  if (path.endsWith(".webmanifest")) return "application/manifest+json; charset=utf-8";
  if (path.endsWith(".json")) return "application/json; charset=utf-8";
  if (path.endsWith(".png")) return "image/png";
  if (path.endsWith(".ico")) return "image/x-icon";
  return "application/octet-stream";
}

// 优先服务 LittleFS 中的 .gz 静态压缩文件（严禁暴露 /config.json 密钥文件！）
bool serveLittleFsAsset(const String& rawUri) {
  String path = rawUri;
  int q = path.indexOf('?');
  if (q >= 0) path = path.substring(0, q);
  if (path == "/" || path.length() == 0) path = "/index.html";
  if (path == "/config.json" || path.indexOf("..") >= 0) return false;

  String gzPath = path + ".gz";
  bool isGz = false;
  String openPath = path;
  if (LittleFS.exists(gzPath)) {
    openPath = gzPath;
    isGz = true;
  } else if (!LittleFS.exists(path)) {
    return false;
  }

  File f = LittleFS.open(openPath, "r");
  if (!f) return false;
  if (isGz) gServer.sendHeader("Content-Encoding", "gzip");
  if (path.startsWith("/a/")) {
    gServer.sendHeader("Cache-Control", "public, max-age=86400");
  } else {
    gServer.sendHeader("Cache-Control", "no-cache");
  }
  gServer.streamFile(f, guessMimeType(path));
  f.close();
  return true;
}

void setupRoutes() {
  const char* headerKeys[] = {"Authorization"};
  gServer.collectHeaders(headerKeys, 1);

  gServer.on("/", HTTP_GET, []() {
    if (!serveLittleFsAsset("/index.html")) {
      gServer.send(200, "text/plain", "WifiRack v4.3 API Ready. Run webapp build:esp32 & Upload Filesystem Image.");
    }
  });

  gServer.on("/api/status", HTTP_GET, []() {
    sendStatusJson();
  });

  gServer.on("/api/scan", HTTP_POST, []() {
    if (!checkAuth()) return;
    int found = gWake.scanSSIDs(gHw);
    pushLog("手动 SSID 扫描完成，共发现 " + String(found) + " 个热点");
    sendStatusJson();
  });

  // 按 SSID / 场站名 / 槽位号 动态唤醒 (无需固定槽位！返回 jobId 供 /api/job 轮询)
  auto handleWakeRequest = [](bool isPrewake) {
    if (!checkAuth()) return;
    JsonDocument doc;
    if (gServer.hasArg("plain") && gServer.arg("plain").length() > 0) {
      if (deserializeJson(doc, gServer.arg("plain"))) {
        sendCorsHeaders();
        gServer.send(400, "application/json", "{\"error\":\"bad json\"}");
        return;
      }
    }
    String ssid = pickJsonStr(doc, "ssid", "wifiSsid");
    String name = pickJsonStr(doc, "name");
    String pass = pickJsonStr(doc, "wifiPass", "wifiPassword");
    bool allowColdBoot = doc["allowColdBoot"] | true;
    int slot = doc["slot"] | 0;

    uint32_t jid = 0;
    if (slot >= 1 && slot <= 6) {
      jid = gWake.enqueueWakeSlot((int8_t)(slot - 1));
    } else {
      jid = gWake.enqueueWakeBySsid(ssid, name, pass, allowColdBoot, isPrewake);
    }
    WakeJob* j = gWake.findJob(jid);
    JsonDocument resp;
    if (j) {
      fillJobJson(resp, *j);
      sendJsonDoc(200, resp);
    } else {
      resp["ok"] = false;
      resp["error"] = "enqueue_failed";
      sendJsonDoc(500, resp);
    }
  };

  gServer.on("/api/wake", HTTP_POST, [handleWakeRequest]() { handleWakeRequest(false); });
  gServer.on("/api/prewake", HTTP_POST, [handleWakeRequest]() { handleWakeRequest(true); });

  gServer.on("/api/job", HTTP_GET, []() {
    sendCorsHeaders();
    uint32_t jid = (uint32_t)gServer.arg("id").toInt();
    WakeJob* j = gWake.findJob(jid);
    JsonDocument resp;
    if (!j) {
      resp["ok"] = false;
      resp["error"] = "job_not_found";
      sendJsonDoc(404, resp);
      return;
    }
    fillJobJson(resp, *j);
    sendJsonDoc(200, resp);
  });

  // 全槽动态认槽 (脉冲定位在线设备 + 差集唤醒离线设备)
  gServer.on("/api/discover", HTTP_POST, []() {
    if (!checkAuth()) return;
    uint32_t jid = gWake.enqueueDiscoverAll();
    WakeJob* j = gWake.findJob(jid);
    JsonDocument resp;
    if (j) fillJobJson(resp, *j);
    else resp["ok"] = false;
    sendJsonDoc(200, resp);
  });

  // 同步 EXE 场站档案 (名称 + SSID + 密码)，彻底解耦槽位与业务配置
  gServer.on("/api/sync-profiles", HTTP_POST, []() {
    if (!checkAuth()) return;
    JsonDocument doc;
    if (deserializeJson(doc, gServer.arg("plain"))) {
      sendCorsHeaders();
      gServer.send(400, "application/json", "{\"error\":\"bad json\"}");
      return;
    }
    JsonArray arr = doc["profiles"].is<JsonArray>() ? doc["profiles"].as<JsonArray>() : doc.as<JsonArray>();
    int n = applySyncedProfiles(arr);
    JsonDocument resp;
    resp["ok"] = true;
    resp["count"] = n;
    sendJsonDoc(200, resp);
  });

  gServer.on("/api/profiles", HTTP_GET, []() {
    sendCorsHeaders();
    JsonDocument doc;
    JsonArray arr = doc["profiles"].to<JsonArray>();
    for (uint8_t i = 0; i < gProfileCount; i++) {
      JsonObject o = arr.add<JsonObject>();
      o["name"] = gProfiles[i].name;
      o["ssid"] = gProfiles[i].ssid;
      o["hasPass"] = gProfiles[i].wifiPass.length() > 0;
    }
    sendJsonDoc(200, doc);
  });

  gServer.on("/api/wake-all", HTTP_POST, []() {
    if (!checkAuth()) return;
    uint32_t jid = gWake.enqueueWakeAll();
    JsonDocument doc;
    fillStatusJson(doc, gHw, gWake);
    doc["jobId"] = jid;
    sendJsonDoc(200, doc);
  });

  gServer.on("/api/power-config", HTTP_POST, []() {
    if (!checkAuth()) return;
    JsonDocument doc;
    if (deserializeJson(doc, gServer.arg("plain"))) {
      sendCorsHeaders();
      gServer.send(400, "application/json", "{\"error\":\"bad json\"}");
      return;
    }
    if (!doc["maxConcurrent"].isNull()) gCfg.maxConcurrentCharge = constrain(doc["maxConcurrent"].as<int>(), 1, 6);
    if (!doc["onInsertMin"].isNull()) gCfg.onInsertChargeMin = constrain(doc["onInsertMin"].as<int>(), 0, 180);
    if (!doc["chargeCutoffPct"].isNull()) gCfg.chargeCutoffPct = constrain(doc["chargeCutoffPct"].as<int>(), 60, 100);
    if (!doc["lowBattChargePct"].isNull()) gCfg.lowBattChargePct = constrain(doc["lowBattChargePct"].as<int>(), 5, 70);
    if (!doc["autoDiscoverOnInsert"].isNull()) gCfg.autoDiscoverOnInsert = doc["autoDiscoverOnInsert"].as<bool>();
    saveConfigToFS();
    pushLog("已保存电源与保护设置: 并发=" + String(gCfg.maxConcurrentCharge) +
            " 落座充=" + String(gCfg.onInsertChargeMin) + "min 截止=" + String(gCfg.chargeCutoffPct) + "%");
    sendStatusJson();
  });

  gServer.on("/api/selftest", HTTP_POST, []() {
    if (!checkAuth()) return;
    bool okPca = gHw.probeI2C(0x40);
    bool okRtc = gHw.probeI2C(0x68);
    bool okOled = gHw.probeI2C(0x3C);
    bool okIna1 = gHw.probeI2C(0x41);
    bool okIna2 = gHw.probeI2C(0x42);
    bool okMcp = gHw.probeI2C(MCP23017_ADDR);
    gHw.inaOk[0] = okIna1;
    gHw.inaOk[1] = okIna2;
    gHw.mcpOk = okMcp;
    if (okIna1) gHw.initIna3221(0x41);
    if (okIna2) gHw.initIna3221(0x42);
    if (okMcp) gHw.initMcp23017();
    float v = gHw.readBusVolts();
    for (int i = 0; i < 6; i++) {
      gHw.leds[i] = CRGB(40, 180, 255);
      FastLED.show();
      if (okMcp) gHw.setMcpLedMask((uint8_t)(~(1u << i)));
      delay(80);
    }
    gHw.updateLeds();
    String msg = String("自检: PCA9685=") + (okPca ? "OK" : "缺") +
                 " DS3231=" + (okRtc ? "OK" : "缺") +
                 " OLED=" + (okOled ? "OK" : "缺") +
                 " INA1=" + (okIna1 ? "OK" : "缺") +
                 " INA2=" + (okIna2 ? "OK" : "缺") +
                 " MCP=" + (okMcp ? "OK" : "缺") +
                 " 5V=" + String(v, 2) + "V";
    pushLog(msg);
    JsonDocument doc;
    doc["pca9685"] = okPca;
    doc["ds3231"] = okRtc;
    doc["oled"] = okOled;
    doc["ina1"] = okIna1;
    doc["ina2"] = okIna2;
    doc["mcp23017"] = okMcp;
    doc["busVolts"] = serialized(String(v, 2));
    doc["summary"] = msg;
    sendJsonDoc(200, doc);
  });

  gServer.on("/api/wifi", HTTP_POST, []() {
    if (!checkAuth()) return;
    JsonDocument doc;
    if (deserializeJson(doc, gServer.arg("plain"))) {
      sendCorsHeaders();
      gServer.send(400, "application/json", "{\"error\":\"bad json\"}");
      return;
    }
    gCfg.wifiSsid = doc["ssid"] | "";
    gCfg.wifiPass = doc["pass"] | "";
    saveConfigToFS();
    pushLog("已保存局域网 Wi-Fi：" + gCfg.wifiSsid + "，重启重连并同步 NTP");
    sendCorsHeaders();
    gServer.send(200, "application/json", "{\"ok\":true}");
    delay(800);
    ESP.restart();
  });

  gServer.on("/api/batch-schedule", HTTP_POST, []() {
    if (!checkAuth()) return;
    JsonDocument doc;
    if (deserializeJson(doc, gServer.arg("plain"))) {
      sendCorsHeaders();
      gServer.send(400, "application/json", "{\"error\":\"bad json\"}");
      return;
    }
    bool enabled = doc["en"] | true;
    String timeStr = doc["time"] | "08:00";
    int h = timeStr.substring(0, 2).toInt();
    int m = timeStr.substring(3, 5).toInt();
    uint8_t days = doc["days"] | 0b0011111;
    String action = doc["action"] | "smart_wake";
    JsonArray ids = doc["slots"];
    if (ids.isNull() || ids.size() == 0) {
      for (int idx = 0; idx < 6; idx++) {
        gSlots[idx].scheduleCount = 1;
        gSlots[idx].schedules[0] = {enabled, days, (uint8_t)h, (uint8_t)m, action};
      }
    } else {
      for (JsonVariant v : ids) {
        int idx = v.as<int>() - 1;
        if (idx >= 0 && idx < 6) {
          gSlots[idx].scheduleCount = 1;
          gSlots[idx].schedules[0] = {enabled, days, (uint8_t)h, (uint8_t)m, action};
        }
      }
    }
    saveConfigToFS();
    pushLog(String(enabled ? "已开启" : "已关闭") + "定时唤醒 " + timeStr);
    sendStatusJson();
  });

  // 多条定时计划全量同步（按「场站 SSID / 全部场站」解耦槽位，随身 Wi-Fi 可任意插拔）
  gServer.on("/api/schedules", HTTP_POST, []() {
    if (!checkAuth()) return;
    JsonDocument doc;
    if (deserializeJson(doc, gServer.arg("plain"))) {
      sendCorsHeaders();
      gServer.send(400, "application/json", "{\"error\":\"bad json\"}");
      return;
    }
    JsonArray list = doc["schedules"].is<JsonArray>() ? doc["schedules"].as<JsonArray>() : doc.as<JsonArray>();
    gScheduleCount = 0;
    for (int i = 0; i < 6; i++) gSlots[i].scheduleCount = 0;
    for (JsonVariant item : list) {
      if (gScheduleCount >= MAX_SCHEDULES) break;
      StationSchedule& sc = gSchedules[gScheduleCount++];
      sc.enabled = item["en"] | true;
      String timeStr = item["time"] | "08:00";
      sc.hour = (uint8_t)constrain(timeStr.substring(0, 2).toInt(), 0, 23);
      sc.minute = (uint8_t)constrain(timeStr.substring(3, 5).toInt(), 0, 59);
      sc.daysMask = item["days"] | 0b0011111;
      sc.action = String(item["action"] | "smart_wake");
      sc.label = String(item["label"] | "");
      sc.ssidCount = 0;
      JsonArray ssids = item["ssids"];
      if (!ssids.isNull() && ssids.size() > 0) {
        sc.allStations = item["allStations"] | false;
        for (JsonVariant v : ssids) {
          if (sc.ssidCount >= 6) break;
          String s = v.as<String>();
          s.trim();
          if (s.length() > 0) sc.ssids[sc.ssidCount++] = s;
        }
        if (sc.ssidCount == 0) sc.allStations = true;
      } else {
        sc.allStations = item["allStations"] | true;
      }
    }
    saveConfigToFS();
    pushLog("已保存 " + String(gScheduleCount) + " 条按场站定时计划");
    sendStatusJson();
  });

  // 槽位级 REST 接口 + CORS OPTIONS 预检: /api/slot/{1..6}/{smart-wake|press|charge|calibrate|battery|config}
  gServer.onNotFound([]() {
    if (gServer.method() == HTTP_OPTIONS) {
      sendCorsHeaders();
      gServer.send(204);
      return;
    }
    String uri = gServer.uri();
    if (gServer.method() == HTTP_GET && !uri.startsWith("/api/")) {
      if (serveLittleFsAsset(uri)) return;
      // SPA 路由回退（前端页面路径直接返回 index.html.gz）
      if (uri.indexOf('.') < 0 && serveLittleFsAsset("/index.html")) return;
      gServer.send(404, "text/plain", "Not Found");
      return;
    }
    if (!uri.startsWith("/api/slot/")) {
      sendCorsHeaders();
      gServer.send(404, "application/json", "{\"error\":\"not found\"}");
      return;
    }
    if (!checkAuth()) return;
    int slash = uri.indexOf('/', 10);
    if (slash < 0) { gServer.send(400, "application/json", "{\"error\":\"bad slot\"}"); return; }
    int idx = uri.substring(10, slash).toInt() - 1;
    String op = uri.substring(slash + 1);
    if (idx < 0 || idx >= 6) { gServer.send(400, "application/json", "{\"error\":\"slot out of range\"}"); return; }

    JsonDocument doc;
    if (gServer.hasArg("plain")) deserializeJson(doc, gServer.arg("plain"));

    if (op == "smart-wake") {
      gWake.enqueueWakeSlot((int8_t)idx);
    } else if (op == "press") {
      bool isLong = (String(doc["mode"] | "short") == "long");
      gHw.pressSlot(idx, isLong);
      gSlots[idx].lastEvent = isLong ? "手动长按" : "手动短按";
    } else if (op == "charge") {
      bool on = doc["on"] | (!gSlots[idx].charging);
      uint16_t mins = doc["minutes"] | gCfg.onInsertChargeMin;
      gHw.setCharge(idx, on, mins);
    } else if (op == "calibrate") {
      int r = constrain((int)(doc["restDeg"] | gSlots[idx].restDeg), 0, 180);
      int p = constrain((int)(doc["pressDeg"] | gSlots[idx].pressDeg), 0, 180);
      gSlots[idx].restDeg = r;
      gSlots[idx].pressDeg = p;
      saveConfigToFS();
      if (doc["test"] | false) gHw.testCalibrate(idx, r, p);
    } else if (op == "battery") {
      gWake.enqueueBatterySlot((int8_t)idx);
    } else if (op == "config") {
      if (doc["name"].is<const char*>()) gSlots[idx].name = doc["name"].as<String>();
      if (doc["ssid"].is<const char*>()) {
        String s = doc["ssid"].as<String>();
        s.trim();
        bool manual = doc["manualBind"] | (s.length() > 0);
        bindSlotSsid(idx, s, false, manual);
      }
      if (doc["wifiPass"].is<const char*>()) {
        String pw = doc["wifiPass"].as<String>();
        gSlots[idx].wifiPass = pw;
        if (gSlots[idx].ssid.length() > 0 && pw.length() > 0) {
          upsertProfile(gSlots[idx].name, gSlots[idx].ssid, pw);
        }
      }
      if (doc["schedules"].is<JsonArray>()) {
        JsonArray sj = doc["schedules"];
        gSlots[idx].scheduleCount = min((int)sj.size(), 4);
        for (int j = 0; j < gSlots[idx].scheduleCount; j++) {
          String ts = sj[j]["time"] | "08:00";
          gSlots[idx].schedules[j].enabled = sj[j]["en"] | true;
          gSlots[idx].schedules[j].daysMask = sj[j]["days"] | 0b0011111;
          gSlots[idx].schedules[j].hour = ts.substring(0, 2).toInt();
          gSlots[idx].schedules[j].minute = ts.substring(3, 5).toInt();
          gSlots[idx].schedules[j].action = sj[j]["action"] | "smart_wake";
        }
      }
      saveConfigToFS();
      pushLog(gSlots[idx].name + " 槽位配置已保存 (SSID=" + gSlots[idx].ssid + ")");
    }
    sendStatusJson();
  });

  gServer.begin();
}

void setup() {
  Serial.begin(115200);
  LittleFS.begin(true);
  initDefaultState();
  loadConfigFromFS();

  gHw.begin();
  gWake.begin();
  gWake.onYield = onWakeYield;
  gOled.begin();
  setupNetwork();
  setupRoutes();

  gWake.scanSSIDs(gHw);
  pushLog(String("WifiRack v") + FW_VERSION + " 启动完成 (支持动态认槽 + HTTP/串口双控)");
}

void loop() {
  gServer.handleClient();
  gSerialRpc.poll(gHw, gWake);
  gHw.tick();
  gWake.processQueue(gHw);
  gWake.tick(gHw);
  gOled.tick(gHw, gWake);
}
