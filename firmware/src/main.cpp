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

SlotState       gSlots[6];
SystemConfig    gCfg;
String          gLogs[20];
uint8_t         gLogHead = 0;

HardwareCtrl    gHw;
SmartWakeEngine gWake;
OledUi          gOled;
WebServer       gServer(80);

bool checkAuth() {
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

void sendStatusJson() {
  JsonDocument doc;
  doc["version"] = FW_VERSION;
  doc["time"] = gWake.nowString();
  doc["nextWake"] = gWake.nextScheduleHint();
  doc["rtcOk"] = gWake.rtcOk;
  doc["ina1Ok"] = gHw.inaOk[0];
  doc["ina2Ok"] = gHw.inaOk[1];
  doc["busVolts"] = serialized(String(gHw.busVolts, 2));
  doc["maxConcurrent"] = gCfg.maxConcurrentCharge;
  doc["onInsertMin"] = gCfg.onInsertChargeMin;
  doc["chargeCutoffPct"] = gCfg.chargeCutoffPct;
  doc["lowBattChargePct"] = gCfg.lowBattChargePct;
  doc["ip"] = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();

  JsonArray slots = doc["slots"].to<JsonArray>();
  for (int i = 0; i < 6; i++) {
    JsonObject o = slots.add<JsonObject>();
    o["id"] = gSlots[i].id;
    o["name"] = gSlots[i].name;
    o["ssid"] = gSlots[i].ssid;
    o["hasPass"] = gSlots[i].wifiPass.length() > 0;
    o["present"] = gSlots[i].present;
    o["wifiOnline"] = gSlots[i].wifiOnline;
    o["rssi"] = gSlots[i].rssi;
    o["batteryPct"] = gSlots[i].batteryPct;
    o["chargeMa"] = roundf(gSlots[i].chargeMa);
    o["chargeStage"] = gSlots[i].chargeStage;
    o["charging"] = gSlots[i].charging;
    o["pressing"] = gSlots[i].pressing;
    o["fault"] = gSlots[i].fault;
    o["lastEvent"] = gSlots[i].lastEvent;
    o["restDeg"] = gSlots[i].restDeg;
    o["pressDeg"] = gSlots[i].pressDeg;
    JsonArray sj = o["schedules"].to<JsonArray>();
    for (int j = 0; j < gSlots[i].scheduleCount; j++) {
      JsonObject job = sj.add<JsonObject>();
      job["en"] = gSlots[i].schedules[j].enabled;
      job["days"] = gSlots[i].schedules[j].daysMask;
      char tb[8];
      snprintf(tb, sizeof(tb), "%02d:%02d", gSlots[i].schedules[j].hour, gSlots[i].schedules[j].minute);
      job["time"] = String(tb);
      job["action"] = gSlots[i].schedules[j].action;
    }
  }

  JsonArray logs = doc["logs"].to<JsonArray>();
  for (int k = 0; k < 20; k++) {
    int idx = (gLogHead - 1 - k + 20) % 20;
    if (gLogs[idx].length() > 0) logs.add(gLogs[idx]);
  }

  String out;
  serializeJson(doc, out);
  gServer.send(200, "application/json", out);
}

void setupNetwork() {
  WiFi.mode(WIFI_AP_STA);
  if (gCfg.wifiSsid.length() > 0) {
    WiFi.begin(gCfg.wifiSsid.c_str(), gCfg.wifiPass.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(250);
  }
  if (WiFi.status() == WL_CONNECTED) {
    pushLog("已连接局域网：" + WiFi.localIP().toString());
    gWake.syncNtpToRtc();
  } else {
    WiFi.softAP("WifiRack-Setup", "12345678");
    pushLog("已开启配网热点 WifiRack-Setup (192.168.4.1)");
  }
  MDNS.begin("wifirack");
}

void setupRoutes() {
  const char* headerKeys[] = {"Authorization"};
  gServer.collectHeaders(headerKeys, 1);

  gServer.on("/", HTTP_GET, []() {
    if (LittleFS.exists("/index.html")) {
      File f = LittleFS.open("/index.html", "r");
      gServer.streamFile(f, "text/html");
      f.close();
    } else {
      gServer.send(200, "text/plain", "WifiRack v4.2 API Ready. Upload data/index.html to LittleFS.");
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

  // 非阻塞入队：秒回状态，主循环中依次执行并保持欠压/电流保护在线！
  gServer.on("/api/wake-all", HTTP_POST, []() {
    if (!checkAuth()) return;
    gWake.queuedWakeAll = true;
    pushLog("已入队：一键全槽智能闭环开机");
    sendStatusJson();
  });

  // 保存电源与浅充保护参数并持久化到 LittleFS
  gServer.on("/api/power-config", HTTP_POST, []() {
    if (!checkAuth()) return;
    JsonDocument doc;
    if (deserializeJson(doc, gServer.arg("plain"))) {
      gServer.send(400, "application/json", "{\"error\":\"bad json\"}");
      return;
    }
    if (!doc["maxConcurrent"].isNull()) gCfg.maxConcurrentCharge = constrain(doc["maxConcurrent"].as<int>(), 1, 6);
    if (!doc["onInsertMin"].isNull()) gCfg.onInsertChargeMin = constrain(doc["onInsertMin"].as<int>(), 0, 180);
    if (!doc["chargeCutoffPct"].isNull()) gCfg.chargeCutoffPct = constrain(doc["chargeCutoffPct"].as<int>(), 60, 100);
    if (!doc["lowBattChargePct"].isNull()) gCfg.lowBattChargePct = constrain(doc["lowBattChargePct"].as<int>(), 5, 70);
    saveConfigToFS();
    pushLog("已保存电源保护设置: 并发=" + String(gCfg.maxConcurrentCharge) +
            " 落座充=" + String(gCfg.onInsertChargeMin) + "min 截止=" + String(gCfg.chargeCutoffPct) + "%");
    sendStatusJson();
  });

  // 装机一键全项硬件自检：检测全部 5 颗 I2C 器件 (PCA9685 / DS3231 / OLED / INA3221 #1 & #2) + 5V 母线 + 6 路灯珠
  gServer.on("/api/selftest", HTTP_POST, []() {
    if (!checkAuth()) return;
    bool okPca = gHw.probeI2C(0x40);
    bool okRtc = gHw.probeI2C(0x68);
    bool okOled = gHw.probeI2C(0x3C);
    bool okIna1 = gHw.probeI2C(0x41);
    bool okIna2 = gHw.probeI2C(0x42);
    gHw.inaOk[0] = okIna1;
    gHw.inaOk[1] = okIna2;
    if (okIna1) gHw.initIna3221(0x41);
    if (okIna2) gHw.initIna3221(0x42);
    float v = gHw.readBusVolts();
    for (int i = 0; i < 6; i++) {
      gHw.leds[i] = CRGB(40, 180, 255);
      FastLED.show();
      delay(80);
    }
    gHw.updateLeds();
    String msg = String("自检: PCA9685=") + (okPca ? "OK" : "缺") +
                 " DS3231=" + (okRtc ? "OK" : "缺") +
                 " OLED=" + (okOled ? "OK" : "缺") +
                 " INA1(0x41)=" + (okIna1 ? "OK" : "缺") +
                 " INA2(0x42)=" + (okIna2 ? "OK" : "缺") +
                 " 5V=" + String(v, 2) + "V";
    pushLog(msg);
    JsonDocument doc;
    doc["pca9685"] = okPca;
    doc["ds3231"] = okRtc;
    doc["oled"] = okOled;
    doc["ina1"] = okIna1;
    doc["ina2"] = okIna2;
    doc["busVolts"] = serialized(String(v, 2));
    doc["summary"] = msg;
    String out;
    serializeJson(doc, out);
    gServer.send(200, "application/json", out);
  });

  gServer.on("/api/wifi", HTTP_POST, []() {
    if (!checkAuth()) return;
    JsonDocument doc;
    if (deserializeJson(doc, gServer.arg("plain"))) {
      gServer.send(400, "application/json", "{\"error\":\"bad json\"}");
      return;
    }
    gCfg.wifiSsid = doc["ssid"] | "";
    gCfg.wifiPass = doc["pass"] | "";
    saveConfigToFS();
    pushLog("已保存局域网 Wi-Fi：" + gCfg.wifiSsid + "，重启重连并同步 NTP");
    gServer.send(200, "application/json", "{\"ok\":true}");
    delay(800);
    ESP.restart();
  });

  gServer.on("/api/batch-schedule", HTTP_POST, []() {
    if (!checkAuth()) return;
    JsonDocument doc;
    if (deserializeJson(doc, gServer.arg("plain"))) {
      gServer.send(400, "application/json", "{\"error\":\"bad json\"}");
      return;
    }
    String timeStr = doc["time"] | "08:00";
    int h = timeStr.substring(0, 2).toInt();
    int m = timeStr.substring(3, 5).toInt();
    uint8_t days = doc["days"] | 0b0011111;
    String action = doc["action"] | "smart_wake";
    JsonArray ids = doc["slots"];
    for (JsonVariant v : ids) {
      int idx = v.as<int>() - 1;
      if (idx >= 0 && idx < 6) {
        gSlots[idx].scheduleCount = 1;
        gSlots[idx].schedules[0] = {true, days, (uint8_t)h, (uint8_t)m, action};
      }
    }
    saveConfigToFS();
    pushLog("已批量下发定时计划 " + timeStr + " (" + action + ")");
    sendStatusJson();
  });

  // 槽位级 REST 接口: /api/slot/{1..6}/{smart-wake|press|charge|calibrate|battery|config}
  gServer.onNotFound([]() {
    String uri = gServer.uri();
    if (!uri.startsWith("/api/slot/")) {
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
      gWake.queuedWakeSlot = (int8_t)idx;
      gSlots[idx].lastEvent = "唤醒任务已入队";
      pushLog(gSlots[idx].name + " 智能唤醒已入队执行");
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
      // 非阻塞入队：先发回 HTTP 200 再切 Wi-Fi 连随身 Wi-Fi 读电量，避免手机端 HTTP 断连超时！
      gWake.queuedBattSlot = (int8_t)idx;
      gSlots[idx].lastEvent = "测电量任务已入队";
      pushLog(gSlots[idx].name + " HiLink 测电量已入队 (完成后网页自动刷新)");
    } else if (op == "config") {
      if (doc["name"].is<const char*>()) gSlots[idx].name = doc["name"].as<String>();
      if (doc["ssid"].is<const char*>()) gSlots[idx].ssid = doc["ssid"].as<String>();
      if (doc["wifiPass"].is<const char*>()) gSlots[idx].wifiPass = doc["wifiPass"].as<String>();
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
  gOled.begin();
  setupNetwork();
  setupRoutes();

  gWake.scanSSIDs(gHw);
  pushLog(String("WifiRack v") + FW_VERSION + " 启动完成");
}

void loop() {
  gServer.handleClient();
  gHw.tick();
  gWake.processQueue(gHw);
  gWake.tick(gHw);
  gOled.tick(gHw, gWake);
}
