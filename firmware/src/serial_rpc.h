#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>
#include <WiFi.h>
#include "config.h"
#include "hardware.h"
#include "smart_wake.h"

// 共用状态 JSON 构建器 (HTTP /api/status 与 USB 串口 RPC 保持 100% 同构)
inline void fillStatusJson(JsonDocument& doc, HardwareCtrl& hw, SmartWakeEngine& wake) {
  doc["version"] = FW_VERSION;
  doc["time"] = wake.nowString();
  doc["nextWake"] = wake.nextScheduleHint();
  doc["rtcOk"] = wake.rtcOk;
  doc["ina1Ok"] = hw.inaOk[0];
  doc["ina2Ok"] = hw.inaOk[1];
  doc["mcpOk"] = hw.mcpOk;
  doc["busy"] = wake.busy;
  doc["busVolts"] = serialized(String(hw.busVolts, 2));
  doc["maxConcurrent"] = gCfg.maxConcurrentCharge;
  doc["onInsertMin"] = gCfg.onInsertChargeMin;
  doc["chargeCutoffPct"] = gCfg.chargeCutoffPct;
  doc["lowBattChargePct"] = gCfg.lowBattChargePct;
  doc["autoDiscoverOnInsert"] = gCfg.autoDiscoverOnInsert;
  doc["ip"] = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();

  JsonArray slots = doc["slots"].to<JsonArray>();
  for (int i = 0; i < 6; i++) {
    JsonObject o = slots.add<JsonObject>();
    o["id"] = gSlots[i].id;
    o["name"] = gSlots[i].name;
    o["ssid"] = gSlots[i].ssid;
    o["ssidVerified"] = gSlots[i].ssidVerified;
    o["manualBind"] = gSlots[i].manualBind;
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

  JsonArray vis = doc["visibleKnown"].to<JsonArray>();
  for (int m = 0; m < wake.lastVisibleCount; m++) {
    if (findProfileBySsid(wake.lastVisible[m].ssid) >= 0) {
      JsonObject vo = vis.add<JsonObject>();
      vo["ssid"] = wake.lastVisible[m].ssid;
      vo["rssi"] = wake.lastVisible[m].rssi;
    }
  }

  // 周边 2.4G Wi-Fi 实扫列表（按信号强度由强到弱去重输出，供 H5 配网与设备档案下拉选择）
  JsonArray nearby = doc["nearbyAps"].to<JsonArray>();
  int order[SmartWakeEngine::MAX_SCAN_APS];
  int cnt = wake.lastVisibleCount;
  for (int m = 0; m < cnt; m++) order[m] = m;
  for (int a = 0; a < cnt; a++) {
    for (int b = a + 1; b < cnt; b++) {
      if (wake.lastVisible[order[b]].rssi > wake.lastVisible[order[a]].rssi) {
        int tmp = order[a]; order[a] = order[b]; order[b] = tmp;
      }
    }
  }
  int emitted = 0;
  for (int m = 0; m < cnt && emitted < 16; m++) {
    const String& ss = wake.lastVisible[order[m]].ssid;
    if (ss.length() == 0) continue;
    bool dup = false;
    for (int p = 0; p < m; p++) {
      if (wake.lastVisible[order[p]].ssid == ss) { dup = true; break; }
    }
    if (dup) continue;
    JsonObject no = nearby.add<JsonObject>();
    no["ssid"] = ss;
    no["rssi"] = wake.lastVisible[order[m]].rssi;
    emitted++;
  }

  JsonArray profs = doc["profiles"].to<JsonArray>();
  for (uint8_t i = 0; i < gProfileCount; i++) {
    JsonObject po = profs.add<JsonObject>();
    po["name"] = gProfiles[i].name;
    po["ssid"] = gProfiles[i].ssid;
    po["hasPass"] = gProfiles[i].wifiPass.length() > 0;
  }

  JsonArray scheds = doc["schedules"].to<JsonArray>();
  for (uint8_t i = 0; i < gScheduleCount; i++) {
    JsonObject so = scheds.add<JsonObject>();
    so["en"] = gSchedules[i].enabled;
    so["days"] = gSchedules[i].daysMask;
    char tb[8];
    snprintf(tb, sizeof(tb), "%02d:%02d", gSchedules[i].hour, gSchedules[i].minute);
    so["time"] = String(tb);
    so["action"] = gSchedules[i].action;
    so["label"] = gSchedules[i].label;
    so["allStations"] = gSchedules[i].allStations;
    JsonArray sa = so["ssids"].to<JsonArray>();
    for (uint8_t k = 0; k < gSchedules[i].ssidCount; k++) {
      sa.add(gSchedules[i].ssids[k]);
    }
  }

  JsonArray logs = doc["logs"].to<JsonArray>();
  for (int k = 0; k < 24; k++) {
    int idx = (gLogHead - 1 - k + 24) % 24;
    if (gLogs[idx].length() > 0) logs.add(gLogs[idx]);
  }
}

inline void fillJobJson(JsonDocument& doc, const WakeJob& job) {
  doc["ok"] = true;
  doc["jobId"] = job.id;
  doc["status"] = job.status;
  doc["targetSsid"] = job.targetSsid;
  doc["targetName"] = job.targetName;
  doc["slotId"] = job.resultSlotId;
  doc["rssi"] = job.resultRssi;
  doc["message"] = job.message;
  doc["done"] = (job.status != "queued" && job.status != "running");
  doc["online"] = (job.status == "already_online" || job.status == "woke");
}

inline String pickJsonStr(JsonVariantConst obj, const char* k1, const char* k2 = nullptr) {
  if (!obj[k1].isNull()) {
    String s = obj[k1].as<String>();
    if (s.length() > 0) return s;
  }
  if (k2 && !obj[k2].isNull()) {
    return obj[k2].as<String>();
  }
  return "";
}

// 同步 EXE / H5 场站档案到工作台 (解耦槽位，保留未重填的旧密码，自动给已识别槽位补全场站名与密码)
inline int applySyncedProfiles(JsonArray arr) {
  KnownProfile oldProfiles[MAX_PROFILES];
  uint8_t oldCount = gProfileCount;
  for (uint8_t i = 0; i < oldCount; i++) oldProfiles[i] = gProfiles[i];

  int count = 0;
  gProfileCount = 0;
  for (JsonVariant v : arr) {
    if (gProfileCount >= MAX_PROFILES) break;
    String ssid = pickJsonStr(v, "ssid", "wifiSsid");
    ssid.trim();
    if (ssid.length() == 0) continue;
    String name = pickJsonStr(v, "name");
    if (name.length() == 0) name = ssid;
    String pass = pickJsonStr(v, "wifiPass", "wifiPassword");
    if (pass.length() == 0) {
      for (uint8_t k = 0; k < oldCount; k++) {
        if (oldProfiles[k].ssid == ssid && oldProfiles[k].wifiPass.length() > 0) {
          pass = oldProfiles[k].wifiPass;
          break;
        }
      }
    }
    gProfiles[gProfileCount++] = { name, ssid, pass };
    count++;
    for (int i = 0; i < 6; i++) {
      if (gSlots[i].ssid == ssid) {
        if (name.length() > 0) gSlots[i].name = name;
        if (pass.length() > 0) gSlots[i].wifiPass = pass;
      }
    }
  }
  saveConfigToFS();
  pushLog("已同步 " + String(count) + " 条场站档案");
  return count;
}

// USB 串口 JSON-Line RPC：响应统一带 "@@WIFIRACK@@" 前缀，彻底与普通 [LOG] 日志隔离
// 哪怕机房无 Wi-Fi / 台式机连着不能上网的专网随身 Wi-Fi，也能通过 USB 串口 100% 稳定控制工作台！
class SerialRpc {
public:
  static constexpr const char* PREFIX = "@@WIFIRACK@@";
  String lineBuf;

  void poll(HardwareCtrl& hw, SmartWakeEngine& wake) {
    while (Serial.available()) {
      char c = (char)Serial.read();
      if (c == '\r') continue;
      if (c == '\n') {
        String cmdLine = lineBuf;
        lineBuf = "";
        cmdLine.trim();
        if (cmdLine.length() > 0 && cmdLine.startsWith("{")) {
          handleCommand(cmdLine, hw, wake);
        }
      } else if (lineBuf.length() < 1536) {
        lineBuf += c;
      }
    }
  }

  void sendResp(const String& reqId, JsonDocument& doc) {
    if (reqId.length() > 0) doc["id"] = reqId;
    String out;
    serializeJson(doc, out);
    Serial.print(PREFIX);
    Serial.println(out);
  }

  void handleCommand(const String& raw, HardwareCtrl& hw, SmartWakeEngine& wake) {
    JsonDocument req;
    if (deserializeJson(req, raw)) {
      JsonDocument err;
      err["ok"] = false;
      err["error"] = "bad_json";
      sendResp("", err);
      return;
    }
    String reqId = req["id"] | "";
    String cmd = req["cmd"] | "";
    JsonDocument resp;

    if (cmd == "ping") {
      resp["ok"] = true;
      resp["version"] = FW_VERSION;
      resp["busy"] = wake.busy;
    } else if (cmd == "status") {
      resp["ok"] = true;
      fillStatusJson(resp, hw, wake);
    } else if (cmd == "scan") {
      int n = wake.scanSSIDs(hw);
      resp["ok"] = true;
      resp["found"] = n;
      fillStatusJson(resp, hw, wake);
    } else if (cmd == "wake" || cmd == "prewake") {
      bool isPrewake = (cmd == "prewake");
      String ssid = pickJsonStr(req, "ssid", "wifiSsid");
      String name = pickJsonStr(req, "name");
      String pass = pickJsonStr(req, "wifiPass", "wifiPassword");
      bool allowColdBoot = req["allowColdBoot"] | true;
      int slot = req["slot"] | 0;
      uint32_t jid = 0;
      if (slot >= 1 && slot <= 6) {
        jid = wake.enqueueWakeSlot((int8_t)(slot - 1));
      } else {
        jid = wake.enqueueWakeBySsid(ssid, name, pass, allowColdBoot, isPrewake);
      }
      WakeJob* j = wake.findJob(jid);
      if (j) {
        fillJobJson(resp, *j);
      } else {
        resp["ok"] = false;
        resp["error"] = "enqueue_failed";
      }
    } else if (cmd == "wake_all") {
      uint32_t jid = wake.enqueueWakeAll();
      WakeJob* j = wake.findJob(jid);
      if (j) fillJobJson(resp, *j);
      else resp["ok"] = false;
    } else if (cmd == "discover") {
      uint32_t jid = wake.enqueueDiscoverAll();
      WakeJob* j = wake.findJob(jid);
      if (j) fillJobJson(resp, *j);
      else resp["ok"] = false;
    } else if (cmd == "job") {
      uint32_t jid = req["jobId"] | 0;
      WakeJob* j = wake.findJob(jid);
      if (j) {
        fillJobJson(resp, *j);
      } else {
        resp["ok"] = false;
        resp["error"] = "job_not_found";
      }
    } else if (cmd == "sync_profiles") {
      if (req["profiles"].is<JsonArray>()) {
        int n = applySyncedProfiles(req["profiles"].as<JsonArray>());
        resp["ok"] = true;
        resp["count"] = n;
      } else {
        resp["ok"] = false;
        resp["error"] = "missing_profiles";
      }
    } else if (cmd == "charge") {
      int slot = req["slot"] | 0;
      if (slot >= 1 && slot <= 6) {
        bool on = req["on"] | (!gSlots[slot - 1].charging);
        uint16_t mins = req["minutes"] | gCfg.onInsertChargeMin;
        resp["ok"] = hw.setCharge((uint8_t)(slot - 1), on, mins);
      } else {
        resp["ok"] = false;
        resp["error"] = "bad_slot";
      }
    } else {
      resp["ok"] = false;
      resp["error"] = "unknown_cmd";
    }
    sendResp(reqId, resp);
  }
};
