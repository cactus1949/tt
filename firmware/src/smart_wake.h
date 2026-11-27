#pragma once
#include <WiFi.h>
#include <HTTPClient.h>
#include <RTClib.h>
#include <time.h>
#include "config.h"
#include "hardware.h"

struct VisibleAp {
  String  ssid;
  int32_t rssi;
};

enum JobType : uint8_t {
  JOB_NONE = 0,
  JOB_WAKE_SSID,
  JOB_WAKE_SLOT,
  JOB_WAKE_ALL,
  JOB_DISCOVER_ALL,
  JOB_IDENTIFY_SLOT,
  JOB_BATTERY_SLOT
};

struct WakeJob {
  uint32_t id = 0;
  JobType  type = JOB_NONE;
  String   targetSsid;
  String   targetName;
  String   wifiPass;
  int8_t   slotIdx = -1;       // 0..5, -1 表示未指定
  bool     allowColdBoot = true;
  bool     isPrewake = false;
  String   status = "queued";  // queued | running | already_online | woke | done | not_found | empty | failed
  int8_t   resultSlotId = 0;   // 1..6, 0 表示未知
  int32_t  resultRssi = -127;
  String   message;
  uint32_t createdMs = 0;
  uint32_t updatedMs = 0;
};

class SmartWakeEngine {
public:
  static constexpr uint8_t MAX_JOBS = 12;
  static constexpr uint8_t MAX_SCAN_APS = 32;

  RTC_DS3231 rtc;
  bool     rtcOk = false;
  int      lastTriggerMinute = -1;
  uint32_t lastAutoScanMs = 0;
  bool     asyncScanning = false;
  bool     busy = false;
  void   (*onYield)() = nullptr;

  WakeJob  jobs[MAX_JOBS];
  uint32_t nextJobId = 1;

  // 最近一次扫描中可见的完整热点列表 (用于给 EXE/H5 汇报「当前在线但未认槽的热点」)
  VisibleAp lastVisible[MAX_SCAN_APS];
  int       lastVisibleCount = 0;

  void begin() {
    rtcOk = rtc.begin();
    if (rtcOk) {
      if (rtc.lostPower()) {
        rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
        pushLog("DS3231 首次上电，已写入编译时间，联网后自动 NTP 校时");
      } else {
        pushLog("DS3231 RTC 就绪：" + nowString());
      }
    } else {
      pushLog("未检测到 DS3231，将退回仅 NTP 校时模式");
    }
  }

  void syncNtpToRtc() {
    if (WiFi.status() != WL_CONNECTED) return;
    configTime(gCfg.tzOffsetSec, 0, "ntp.aliyun.com", "pool.ntp.org");
    struct tm ti;
    if (getLocalTime(&ti, 4000)) {
      if (rtcOk) {
        rtc.adjust(DateTime(ti.tm_year + 1900, ti.tm_mon + 1, ti.tm_mday, ti.tm_hour, ti.tm_min, ti.tm_sec));
      }
      pushLog("NTP 校时成功并写入 DS3231：" + nowString());
    }
  }

  DateTime currentTime() {
    if (rtcOk) return rtc.now();
    struct tm ti;
    if (getLocalTime(&ti, 50)) {
      return DateTime(ti.tm_year + 1900, ti.tm_mon + 1, ti.tm_mday, ti.tm_hour, ti.tm_min, ti.tm_sec);
    }
    return DateTime(2026, 1, 1, 0, 0, 0);
  }

  String nowString() {
    DateTime t = currentTime();
    char buf[24];
    snprintf(buf, sizeof(buf), "%02d:%02d:%02d", t.hour(), t.minute(), t.second());
    return String(buf);
  }

  String nextScheduleHint() {
    DateTime now = currentTime();
    int nowMin = now.hour() * 60 + now.minute();
    int bestDiff = 24 * 60 + 1;
    String bestStr = "--:--";
    auto consider = [&](bool en, uint8_t h, uint8_t m) {
      if (!en) return;
      int jm = h * 60 + m;
      int diff = (jm >= nowMin) ? (jm - nowMin) : (jm + 1440 - nowMin);
      if (diff < bestDiff) {
        bestDiff = diff;
        char b[12];
        snprintf(b, sizeof(b), "%02d:%02d", h, m);
        bestStr = String(b);
      }
    };
    for (uint8_t k = 0; k < gScheduleCount; k++) {
      consider(gSchedules[k].enabled, gSchedules[k].hour, gSchedules[k].minute);
    }
    for (int i = 0; i < 6; i++) {
      for (int j = 0; j < gSlots[i].scheduleCount; j++) {
        const auto& job = gSlots[i].schedules[j];
        consider(job.enabled, job.hour, job.minute);
      }
    }
    return bestStr;
  }

  // 安全等待：持续运行欠压/电流保护，同时继续响应 HTTP 与串口状态查询，绝不冻结系统！
  void safeWait(uint32_t ms, HardwareCtrl& hw) {
    uint32_t t0 = millis();
    while (millis() - t0 < ms) {
      hw.tick();
      if (onYield) onYield();
      delay(30);
    }
  }

  // ======================== 任务队列管理 ========================
  WakeJob* findJob(uint32_t id) {
    if (id == 0) return nullptr;
    for (uint8_t i = 0; i < MAX_JOBS; i++) {
      if (jobs[i].id == id && jobs[i].type != JOB_NONE) return &jobs[i];
    }
    return nullptr;
  }

  WakeJob* allocJobSlot() {
    // 优先找空槽，否则淘汰最老的已完成任务，最坏淘汰最老任务
    int freeIdx = -1;
    int oldestDoneIdx = -1;
    uint32_t oldestDoneMs = UINT32_MAX;
    int oldestAnyIdx = 0;
    uint32_t oldestAnyMs = UINT32_MAX;
    for (uint8_t i = 0; i < MAX_JOBS; i++) {
      if (jobs[i].type == JOB_NONE) { freeIdx = i; break; }
      bool finished = (jobs[i].status != "queued" && jobs[i].status != "running");
      if (finished && jobs[i].updatedMs < oldestDoneMs) {
        oldestDoneMs = jobs[i].updatedMs;
        oldestDoneIdx = i;
      }
      if (jobs[i].createdMs < oldestAnyMs) {
        oldestAnyMs = jobs[i].createdMs;
        oldestAnyIdx = i;
      }
    }
    int pick = (freeIdx >= 0) ? freeIdx : ((oldestDoneIdx >= 0) ? oldestDoneIdx : oldestAnyIdx);
    jobs[pick] = WakeJob();
    jobs[pick].id = nextJobId++;
    jobs[pick].createdMs = millis();
    jobs[pick].updatedMs = jobs[pick].createdMs;
    return &jobs[pick];
  }

  uint32_t enqueueWakeBySsid(const String& ssid, const String& name, const String& pass,
                             bool allowColdBoot = true, bool isPrewake = false) {
    String resolvedSsid = ssid;
    String resolvedName = name;
    String resolvedPass = pass;
    if (resolvedSsid.length() == 0 && resolvedName.length() > 0) {
      int pIdx = findProfileByName(resolvedName);
      if (pIdx >= 0) {
        resolvedSsid = gProfiles[pIdx].ssid;
        if (resolvedPass.length() == 0) resolvedPass = gProfiles[pIdx].wifiPass;
      } else {
        for (int i = 0; i < 6; i++) {
          if (gSlots[i].name == resolvedName && gSlots[i].ssid.length() > 0) {
            resolvedSsid = gSlots[i].ssid;
            break;
          }
        }
      }
    }
    if (resolvedSsid.length() > 0 && (resolvedName.length() > 0 || resolvedPass.length() > 0)) {
      upsertProfile(resolvedName, resolvedSsid, resolvedPass);
    }

    // 去重：若同 SSID 正在排队或运行中，直接复用该 Job ID
    for (uint8_t i = 0; i < MAX_JOBS; i++) {
      if (jobs[i].type == JOB_WAKE_SSID &&
          (jobs[i].status == "queued" || jobs[i].status == "running") &&
          jobs[i].targetSsid == resolvedSsid && resolvedSsid.length() > 0) {
        if (allowColdBoot) jobs[i].allowColdBoot = true;
        return jobs[i].id;
      }
    }

    WakeJob* j = allocJobSlot();
    j->type = JOB_WAKE_SSID;
    j->targetSsid = resolvedSsid;
    j->targetName = resolvedName;
    j->wifiPass = resolvedPass;
    j->allowColdBoot = allowColdBoot;
    j->isPrewake = isPrewake;
    j->status = "queued";
    j->message = isPrewake ? "预唤醒已入队" : "按 SSID 唤醒已入队";
    pushLog((isPrewake ? "预唤醒入队: " : "唤醒入队: ") + (resolvedSsid.length() ? resolvedSsid : resolvedName));
    return j->id;
  }

  uint32_t enqueueWakeSlot(int8_t slotIdx) {
    if (slotIdx < 0 || slotIdx >= 6) return 0;
    for (uint8_t i = 0; i < MAX_JOBS; i++) {
      if (jobs[i].type == JOB_WAKE_SLOT && jobs[i].slotIdx == slotIdx &&
          (jobs[i].status == "queued" || jobs[i].status == "running")) {
        return jobs[i].id;
      }
    }
    WakeJob* j = allocJobSlot();
    j->type = JOB_WAKE_SLOT;
    j->slotIdx = slotIdx;
    j->targetSsid = gSlots[slotIdx].ssid;
    j->status = "queued";
    j->message = "槽位唤醒已入队";
    gSlots[slotIdx].lastEvent = "唤醒任务已入队";
    pushLog(gSlots[slotIdx].name + " 唤醒已入队");
    return j->id;
  }

  uint32_t enqueueWakeAll() {
    for (uint8_t i = 0; i < MAX_JOBS; i++) {
      if (jobs[i].type == JOB_WAKE_ALL &&
          (jobs[i].status == "queued" || jobs[i].status == "running")) {
        return jobs[i].id;
      }
    }
    WakeJob* j = allocJobSlot();
    j->type = JOB_WAKE_ALL;
    j->status = "queued";
    j->message = "全槽唤醒已入队";
    pushLog("已入队：一键全槽智能闭环开机");
    return j->id;
  }

  uint32_t enqueueDiscoverAll() {
    for (uint8_t i = 0; i < MAX_JOBS; i++) {
      if (jobs[i].type == JOB_DISCOVER_ALL &&
          (jobs[i].status == "queued" || jobs[i].status == "running")) {
        return jobs[i].id;
      }
    }
    WakeJob* j = allocJobSlot();
    j->type = JOB_DISCOVER_ALL;
    j->status = "queued";
    j->message = "动态认槽已入队";
    pushLog("已入队：全槽动态识别 SSID");
    return j->id;
  }

  uint32_t enqueueIdentifySlot(int8_t slotIdx) {
    if (slotIdx < 0 || slotIdx >= 6) return 0;
    for (uint8_t i = 0; i < MAX_JOBS; i++) {
      if (jobs[i].type == JOB_IDENTIFY_SLOT && jobs[i].slotIdx == slotIdx &&
          (jobs[i].status == "queued" || jobs[i].status == "running")) {
        return jobs[i].id;
      }
    }
    WakeJob* j = allocJobSlot();
    j->type = JOB_IDENTIFY_SLOT;
    j->slotIdx = slotIdx;
    j->status = "queued";
    j->message = "新插设备自动认槽已入队";
    return j->id;
  }

  uint32_t enqueueBatterySlot(int8_t slotIdx) {
    if (slotIdx < 0 || slotIdx >= 6) return 0;
    for (uint8_t i = 0; i < MAX_JOBS; i++) {
      if (jobs[i].type == JOB_BATTERY_SLOT && jobs[i].slotIdx == slotIdx &&
          (jobs[i].status == "queued" || jobs[i].status == "running")) {
        return jobs[i].id;
      }
    }
    WakeJob* j = allocJobSlot();
    j->type = JOB_BATTERY_SLOT;
    j->slotIdx = slotIdx;
    j->status = "queued";
    j->message = "测电量已入队";
    gSlots[slotIdx].lastEvent = "测电量任务已入队";
    pushLog(gSlots[slotIdx].name + " HiLink 测电量已入队");
    return j->id;
  }

  // ======================== SSID 扫描与差集分析 ========================
  void applyScanResults(int n, HardwareCtrl& hw, VisibleAp* outList = nullptr, int* outCount = nullptr) {
    for (int i = 0; i < 6; i++) {
      gSlots[i].wifiOnline = false;
      gSlots[i].rssi = -127;
    }
    lastVisibleCount = 0;
    int copied = 0;
    if (n > 0) {
      for (int k = 0; k < n; k++) {
        String found = WiFi.SSID(k);
        int32_t rssi = WiFi.RSSI(k);
        if (found.length() == 0) continue;

        // 保留同名热点最强信号
        int exist = -1;
        for (int m = 0; m < lastVisibleCount; m++) {
          if (lastVisible[m].ssid == found) { exist = m; break; }
        }
        if (exist >= 0) {
          if (rssi > lastVisible[exist].rssi) lastVisible[exist].rssi = rssi;
        } else if (lastVisibleCount < MAX_SCAN_APS) {
          lastVisible[lastVisibleCount++] = { found, rssi };
        }

        for (int i = 0; i < 6; i++) {
          if (gSlots[i].ssid.length() > 0 && found == gSlots[i].ssid) {
            gSlots[i].wifiOnline = true;
            if (rssi > gSlots[i].rssi) gSlots[i].rssi = rssi;
          }
        }
      }
    }
    if (outList && outCount) {
      for (int m = 0; m < lastVisibleCount; m++) {
        outList[copied++] = lastVisible[m];
      }
      *outCount = copied;
    }
    WiFi.scanDelete();
    hw.updateLeds();
  }

  int scanSSIDs(HardwareCtrl& hw, VisibleAp* outList = nullptr, int* outCount = nullptr) {
    asyncScanning = false;
    int n = WiFi.scanNetworks(false, false);
    applyScanResults(n, hw, outList, outCount);
    return n;
  }

  int findInVisible(const VisibleAp* list, int count, const String& ssid) const {
    if (ssid.length() == 0) return -1;
    for (int i = 0; i < count; i++) {
      if (list[i].ssid == ssid) return i;
    }
    return -1;
  }

  // 对比按压前后快照，选出本槽新出现的最可信随身 Wi-Fi SSID
  String pickNewStrongSsid(const VisibleAp* before, int beforeN,
                           const VisibleAp* after, int afterN,
                           const String& preferredSsid,
                           int32_t* outRssi = nullptr) {
    // 1. 若目标 SSID 直接在 after 出现，直接命中
    if (preferredSsid.length() > 0) {
      int hit = findInVisible(after, afterN, preferredSsid);
      if (hit >= 0) {
        if (outRssi) *outRssi = after[hit].rssi;
        return after[hit].ssid;
      }
    }
    // 2. 优先匹配「新出现且在已同步场站档案 gProfiles 中」的热点
    int bestKnown = -1;
    int32_t bestKnownRssi = -127;
    int bestNear = -1;
    int32_t bestNearRssi = -127;
    for (int i = 0; i < afterN; i++) {
      if (findInVisible(before, beforeN, after[i].ssid) >= 0) continue;
      if (findProfileBySsid(after[i].ssid) >= 0) {
        if (after[i].rssi > bestKnownRssi) {
          bestKnownRssi = after[i].rssi;
          bestKnown = i;
        }
      } else if (after[i].rssi >= NEAR_RSSI_THRESHOLD && after[i].rssi > bestNearRssi) {
        bestNearRssi = after[i].rssi;
        bestNear = i;
      }
    }
    if (bestKnown >= 0) {
      if (outRssi) *outRssi = bestKnownRssi;
      return after[bestKnown].ssid;
    }
    if (bestNear >= 0) {
      if (outRssi) *outRssi = bestNearRssi;
      return after[bestNear].ssid;
    }
    return "";
  }

  // ======================== HiLink 状态读取 (电量 + 充电位) ========================
  // 需已连上目标随身 Wi-Fi；读取 BatteryPercent (0..100) 与 BatteryStatus (1=充电中, 0=未充)
  bool fetchHiLinkStatusConnected(int& outPct, int& outChargeBit) {
    outPct = -1;
    outChargeBit = -1;
    String sesCookie = "";
    {
      HTTPClient httpTok;
      httpTok.setTimeout(2500);
      httpTok.begin("http://192.168.8.1/api/webserver/SesTokInfo");
      if (httpTok.GET() == 200) {
        String tokXml = httpTok.getString();
        int s1 = tokXml.indexOf("<SesInfo>");
        int s2 = tokXml.indexOf("</SesInfo>");
        if (s1 >= 0 && s2 > s1) sesCookie = tokXml.substring(s1 + 9, s2);
      }
      httpTok.end();
    }
    HTTPClient http;
    http.setTimeout(2500);
    http.begin("http://192.168.8.1/api/monitoring/status");
    if (sesCookie.length() > 0) http.addHeader("Cookie", sesCookie);
    int code = http.GET();
    bool ok = false;
    if (code == 200) {
      String xml = http.getString();
      int p1 = xml.indexOf("<BatteryPercent>");
      int p2 = xml.indexOf("</BatteryPercent>");
      if (p1 >= 0 && p2 > p1) {
        outPct = constrain(xml.substring(p1 + 16, p2).toInt(), 0, 100);
        ok = true;
      }
      int c1 = xml.indexOf("<BatteryStatus>");
      int c2 = xml.indexOf("</BatteryStatus>");
      if (c1 >= 0 && c2 > c1) {
        outChargeBit = xml.substring(c1 + 15, c2).toInt();
        ok = true;
      }
    }
    http.end();
    return ok;
  }

  void reconnectLanWifi(HardwareCtrl& hw) {
    if (gCfg.wifiSsid.length() == 0) return;
    WiFi.disconnect(false);
    WiFi.begin(gCfg.wifiSsid.c_str(), gCfg.wifiPass.c_str());
    uint32_t tr = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - tr < 6000) {
      hw.tick();
      delay(120);
    }
  }

  int pollHiLinkBattery(uint8_t idx, HardwareCtrl& hw) {
    if (idx >= 6) return -1;
    SlotState& s = gSlots[idx];
    if (!s.present || s.ssid.length() == 0) return -1;
    String pass = s.wifiPass;
    if (pass.length() == 0) {
      int pIdx = findProfileBySsid(s.ssid);
      if (pIdx >= 0) pass = gProfiles[pIdx].wifiPass;
    }
    s.lastEvent = "连接读电量中...";
    pushLog(s.name + " 正在临时连接 " + s.ssid + " 读取 HiLink 电量...");

    WiFi.disconnect(false);
    WiFi.begin(s.ssid.c_str(), pass.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 7000) {
      hw.tick();
      delay(150);
    }

    int pct = -1;
    int chgBit = -1;
    if (WiFi.status() == WL_CONNECTED) {
      if (fetchHiLinkStatusConnected(pct, chgBit) && pct >= 0) {
        s.batteryPct = (int8_t)pct;
        s.wifiOnline = true;
        s.lastEvent = "电量 " + String(pct) + "%";
        pushLog(s.name + " HiLink 真实电量: " + String(pct) + "%");
        if (s.charging && pct >= gCfg.chargeCutoffPct) {
          hw.setCharge(idx, false);
          s.lastEvent = "达" + String(pct) + "%已断电";
          pushLog(s.name + " 电量达 " + String(pct) + "%，已自动断电防鼓包");
        } else if (!s.charging && pct <= gCfg.lowBattChargePct) {
          hw.setCharge(idx, true, 90);
          pushLog(s.name + " 电量偏低 (" + String(pct) + "%)，已自动开启补电");
        }
      } else {
        s.lastEvent = "HiLink解析失败";
        pushLog(s.name + " HiLink 未返回电量字段");
      }
    } else {
      s.lastEvent = "Wi-Fi连接失败";
      pushLog(s.name + " 无法连接 " + s.ssid + "（确认已开机且已配密码）");
    }
    reconnectLanWifi(hw);
    return pct;
  }

  // 充电脉冲定位法：针对「已经开机在线、但尚未确认插在几号槽」且已知密码的热点
  // 依次点亮未识别在位槽的 MOS 充电开关，检测 HiLink BatteryStatus 跳变为 1，零误按精确定位！
  int probeOnlineSlotsByCharge(HardwareCtrl& hw) {
    VisibleAp vis[MAX_SCAN_APS];
    int visN = 0;
    scanSSIDs(hw, vis, &visN);

    // 收集「当前在线 + 已知密码 + 尚未被某个在位槽 verified 绑定」的热点
    String targets[6];
    String passes[6];
    int targetCount = 0;
    for (int v = 0; v < visN && targetCount < 6; v++) {
      bool alreadyMapped = false;
      for (int i = 0; i < 6; i++) {
        if (gSlots[i].present && gSlots[i].ssidVerified && gSlots[i].ssid == vis[v].ssid) {
          alreadyMapped = true;
          break;
        }
      }
      if (alreadyMapped) continue;
      int pIdx = findProfileBySsid(vis[v].ssid);
      if (pIdx >= 0 && gProfiles[pIdx].wifiPass.length() > 0) {
        targets[targetCount] = gProfiles[pIdx].ssid;
        passes[targetCount] = gProfiles[pIdx].wifiPass;
        targetCount++;
      }
    }
    if (targetCount == 0) return 0;

    bool savedPins[6];
    hw.snapshotChargePins(savedPins);
    int mapped = 0;

    for (int t = 0; t < targetCount; t++) {
      // 检查是否还有未 verified 的在位槽
      int unmappedCount = 0;
      for (int i = 0; i < 6; i++) {
        if (gSlots[i].present && !gSlots[i].ssidVerified) unmappedCount++;
      }
      if (unmappedCount == 0) break;

      pushLog("充电脉冲认槽：连接在线热点 " + targets[t]);
      WiFi.disconnect(false);
      WiFi.begin(targets[t].c_str(), passes[t].c_str());
      uint32_t t0 = millis();
      while (WiFi.status() != WL_CONNECTED && millis() - t0 < 6500) {
        hw.tick();
        delay(120);
      }
      if (WiFi.status() != WL_CONNECTED) continue;

      // 先全断充电确认基线
      for (int i = 0; i < 6; i++) hw.setRawChargePin(i, false);
      safeWait(1500, hw);
      int basePct = -1, baseChg = -1;
      fetchHiLinkStatusConnected(basePct, baseChg);

      for (int i = 0; i < 6; i++) {
        if (!gSlots[i].present || gSlots[i].ssidVerified) continue;
        hw.setRawChargePin(i, true);
        safeWait(1600, hw);
        int pct = -1, chg = -1;
        bool ok = fetchHiLinkStatusConnected(pct, chg);
        hw.setRawChargePin(i, false);
        if (ok && chg == 1 && baseChg != 1) {
          bindSlotSsid(i, targets[t], true);
          gSlots[i].wifiOnline = true;
          if (pct >= 0) gSlots[i].batteryPct = (int8_t)pct;
          gSlots[i].lastEvent = "脉冲认槽成功";
          pushLog("动态认槽命中：槽" + String(i + 1) + " = " + gSlots[i].name + " (" + targets[t] + ")");
          mapped++;
          break;
        }
        safeWait(400, hw);
      }
    }

    hw.restoreChargePins(savedPins);
    reconnectLanWifi(hw);
    if (mapped > 0) saveConfigToFS();
    return mapped;
  }

  // ======================== 核心按压与动态认槽唤醒 ========================
  // 对单槽执行安全短按并做 SSID 差集学习；返回新识别到的 SSID (空串表示无新热点出现)
  String shortPressAndDiff(uint8_t idx, const String& preferredSsid, HardwareCtrl& hw, int32_t* outRssi = nullptr) {
    VisibleAp before[MAX_SCAN_APS], after[MAX_SCAN_APS];
    int beforeN = 0, afterN = 0;
    scanSSIDs(hw, before, &beforeN);

    gSlots[idx].lastEvent = "短按唤醒中";
    pushLog("槽" + String(idx + 1) + " 执行短按唤醒与差集识别");
    hw.pressSlot(idx, false);
    safeWait(WAKE_SHORT_WAIT_MS, hw);
    scanSSIDs(hw, after, &afterN);

    int32_t rssi = -127;
    String found = pickNewStrongSsid(before, beforeN, after, afterN, preferredSsid, &rssi);
    if (found.length() > 0) {
      bindSlotSsid(idx, found, true);
      gSlots[idx].wifiOnline = true;
      gSlots[idx].rssi = rssi;
      gSlots[idx].fault = false;
      gSlots[idx].lastEvent = "识别上线(" + found + ")";
      saveConfigToFS();
      pushLog("槽" + String(idx + 1) + " 识别上线: " + gSlots[idx].name + " (" + found + ", " + String(rssi) + " dBm)");
      if (outRssi) *outRssi = rssi;
    }
    return found;
  }

  // 对单槽执行长按冷启动并做 SSID 差集学习 (仅用于确认离线/待冷启槽位)
  String longPressAndDiff(uint8_t idx, const String& preferredSsid, HardwareCtrl& hw, int32_t* outRssi = nullptr) {
    VisibleAp before[MAX_SCAN_APS], after[MAX_SCAN_APS];
    int beforeN = 0, afterN = 0;
    scanSSIDs(hw, before, &beforeN);

    // 若设备可能亏电，冷启前顺带点亮磁吸充电 15 分钟辅助起机
    if (!gSlots[idx].charging && gSlots[idx].present) {
      hw.setCharge(idx, true, 15);
      safeWait(1500, hw);
    }

    gSlots[idx].lastEvent = "长按冷启中";
    pushLog("槽" + String(idx + 1) + " 执行长按 3.2s 冷启动");
    hw.pressSlot(idx, true);
    safeWait(WAKE_LONG_WAIT_MS, hw);
    scanSSIDs(hw, after, &afterN);

    int32_t rssi = -127;
    String found = pickNewStrongSsid(before, beforeN, after, afterN, preferredSsid, &rssi);
    if (found.length() > 0) {
      bindSlotSsid(idx, found, true);
      gSlots[idx].wifiOnline = true;
      gSlots[idx].rssi = rssi;
      gSlots[idx].fault = false;
      gSlots[idx].lastEvent = "冷启上线(" + found + ")";
      saveConfigToFS();
      pushLog("槽" + String(idx + 1) + " 冷启上线: " + gSlots[idx].name + " (" + found + ", " + String(rssi) + " dBm)");
      if (outRssi) *outRssi = rssi;
    }
    return found;
  }

  // 单槽经典闭环唤醒 (用于 H5 手动点某槽 / DS3231 定时任务)
  bool smartWakeSlot(uint8_t idx, HardwareCtrl& hw) {
    if (idx >= 6) return false;
    SlotState& s = gSlots[idx];
    if (!s.present) {
      s.fault = true;
      s.lastEvent = "空槽跳过";
      pushLog(s.name + " 空槽，取消智能开机");
      hw.updateLeds();
      return false;
    }
    s.fault = false;

    if (s.ssid.length() > 0) {
      s.lastEvent = "预扫SSID...";
      scanSSIDs(hw);
      if (s.wifiOnline) {
        s.ssidVerified = true;
        s.lastEvent = "已在线(跳过)";
        pushLog(s.name + " (" + s.ssid + ") 已在线，跳过按压");
        return true;
      }
    }

    String found = shortPressAndDiff(idx, s.ssid, hw);
    if (found.length() > 0) return true;
    if (s.ssid.length() > 0 && s.wifiOnline) return true;

    found = longPressAndDiff(idx, s.ssid, hw);
    if (found.length() > 0) return true;
    if (s.ssid.length() > 0 && s.wifiOnline) return true;

    s.fault = true;
    s.lastEvent = "唤醒失败(离线)";
    pushLog("警告：槽" + String(idx + 1) + " 短按+长按后仍未发现热点");
    hw.updateLeds();
    return false;
  }

  // 核心动态能力：无需固定槽位！给定目标 SSID，自动查在线 → 试缓存槽 → 动态巡检未定位在位槽 → 唤醒并确认上线
  void runWakeBySsidJob(WakeJob& job, HardwareCtrl& hw) {
    String target = job.targetSsid;
    if (target.length() == 0) {
      job.status = "failed";
      job.message = "未提供目标 SSID 或未知场站名";
      return;
    }

    // Step 0: 先扫描当前空中热点 —— 已经在线则 0 按压秒回！
    VisibleAp vis[MAX_SCAN_APS];
    int visN = 0;
    scanSSIDs(hw, vis, &visN);
    int hit = findInVisible(vis, visN, target);
    if (hit >= 0) {
      int matchedSlot = 0;
      for (int i = 0; i < 6; i++) {
        if (gSlots[i].present && gSlots[i].ssid == target) {
          gSlots[i].wifiOnline = true;
          gSlots[i].rssi = vis[hit].rssi;
          gSlots[i].ssidVerified = true;
          gSlots[i].lastEvent = "已在线(直通)";
          matchedSlot = i + 1;
          break;
        }
      }
      job.status = "already_online";
      job.resultSlotId = (int8_t)matchedSlot;
      job.resultRssi = vis[hit].rssi;
      job.message = "目标热点已在线，无需唤醒";
      pushLog("目标 " + target + " 已在线 (" + String(vis[hit].rssi) + " dBm)，直接返回");
      return;
    }

    // 检查工作台是否有任何在位设备
    int presentCount = 0;
    for (int i = 0; i < 6; i++) if (gSlots[i].present) presentCount++;
    if (presentCount == 0) {
      job.status = "empty";
      job.message = "工作台当前无在位设备";
      pushLog("工作台无在位设备，无法唤醒 " + target);
      return;
    }

    bool triedShort[6] = {false, false, false, false, false, false};

    // Step 1: 若有在位槽缓存命中 target，优先尝试该槽 (顺便自检有没有换槽)
    for (int i = 0; i < 6; i++) {
      if (gSlots[i].present && gSlots[i].ssid == target) {
        triedShort[i] = true;
        int32_t rssi = -127;
        String found = shortPressAndDiff(i, target, hw, &rssi);
        if (found == target) {
          job.status = "woke";
          job.resultSlotId = i + 1;
          job.resultRssi = rssi;
          job.message = "短按唤醒成功 (槽" + String(i + 1) + ")";
          return;
        }
        if (found.length() > 0 && found != target) {
          pushLog("检测到槽" + String(i + 1) + "已更换为 " + found + "，转入全槽动态查找 " + target);
          break;
        }
        // 短按无反应且没有换槽信号 -> 尝试冷启本槽
        if (job.allowColdBoot) {
          String found2 = longPressAndDiff(i, target, hw, &rssi);
          if (found2 == target) {
            job.status = "woke";
            job.resultSlotId = i + 1;
            job.resultRssi = rssi;
            job.message = "长按冷启成功 (槽" + String(i + 1) + ")";
            return;
          }
          if (found2.length() > 0 && found2 != target) {
            pushLog("冷启发现槽" + String(i + 1) + "实际为 " + found2 + "，继续查找 " + target);
          }
        }
        break;
      }
    }

    // Step 2A (100%安全，绝不误关机): 对所有「未确认在线」的在位槽依次执行仅短按搜索
    for (int i = 0; i < 6; i++) {
      if (!gSlots[i].present || triedShort[i]) continue;
      if (gSlots[i].ssidVerified && gSlots[i].wifiOnline) continue;
      triedShort[i] = true;
      int32_t rssi = -127;
      String found = shortPressAndDiff(i, target, hw, &rssi);
      if (found == target) {
        job.status = "woke";
        job.resultSlotId = i + 1;
        job.resultRssi = rssi;
        job.message = "动态搜索短按唤醒成功 (槽" + String(i + 1) + ")";
        return;
      }
    }

    // Step 2B (深睡/关机设备冷启): 先用充电脉冲定位已在线设备，避免误长按已开机槽位
    if (job.allowColdBoot) {
      probeOnlineSlotsByCharge(hw);
      for (int i = 0; i < 6; i++) {
        if (!gSlots[i].present) continue;
        if (gSlots[i].ssidVerified && gSlots[i].wifiOnline) continue;
        int32_t rssi = -127;
        String found = longPressAndDiff(i, target, hw, &rssi);
        if (found == target) {
          job.status = "woke";
          job.resultSlotId = i + 1;
          job.resultRssi = rssi;
          job.message = "动态搜索冷启成功 (槽" + String(i + 1) + ")";
          return;
        }
      }
    }

    job.status = "not_found";
    job.message = "所有在位槽巡检完毕，未发现 " + target;
    pushLog("未能在工作台找到目标热点: " + target);
  }

  void runDiscoverAllJob(WakeJob& job, HardwareCtrl& hw) {
    pushLog("开始全槽动态认槽...");
    // 1. 先用充电脉冲认出已开机在线的设备 (零误关机)
    int mappedByPulse = probeOnlineSlotsByCharge(hw);

    // 2. 对尚未认出的在位槽依次做安全短按差集识别
    int mappedByWake = 0;
    for (int i = 0; i < 6; i++) {
      if (!gSlots[i].present) continue;
      if (gSlots[i].ssidVerified && gSlots[i].wifiOnline) continue;
      String found = shortPressAndDiff(i, gSlots[i].ssid, hw);
      if (found.length() > 0) { mappedByWake++; continue; }
    }

    // 3. 若仍有未认出在位槽，再做一次充电脉冲排除刚刚被唤醒/原本在线的，然后对真离线槽冷启
    probeOnlineSlotsByCharge(hw);
    for (int i = 0; i < 6; i++) {
      if (!gSlots[i].present) continue;
      if (gSlots[i].ssidVerified && gSlots[i].wifiOnline) continue;
      String found = longPressAndDiff(i, gSlots[i].ssid, hw);
      if (found.length() > 0) mappedByWake++;
    }

    job.status = "done";
    job.message = "动态认槽完成：脉冲命中 " + String(mappedByPulse) + " 槽，唤醒识别 " + String(mappedByWake) + " 槽";
    pushLog(job.message);
  }

  void runIdentifyInsertedSlot(uint8_t idx, WakeJob& job, HardwareCtrl& hw) {
    if (idx >= 6 || !gSlots[idx].present) {
      job.status = "empty";
      job.message = "槽位已拔出，取消识别";
      return;
    }
    String found = shortPressAndDiff(idx, gSlots[idx].ssid, hw);
    if (found.length() > 0) {
      job.status = "done";
      job.resultSlotId = idx + 1;
      job.message = "落座自动识别成功：" + found;
    } else {
      job.status = "done";
      job.resultSlotId = idx + 1;
      job.message = "新插设备待下次唤醒/认槽确认";
    }
  }

  void wakeAllPresent(HardwareCtrl& hw) {
    pushLog("开始一键全槽智能闭环开机...");
    for (int i = 0; i < 6; i++) {
      if (gSlots[i].present) smartWakeSlot(i, hw);
    }
    pushLog("全槽智能闭环开机流程结束");
  }

  // 主循环弹出一个排队任务执行 (严格串行防冲突)
  void processQueue(HardwareCtrl& hw) {
    if (busy) return;

    // 拾取前盖 6 颗 HL12C 实体 Wi-Fi 按键触发请求 (单槽直按智能唤醒)
    for (int i = 0; i < 6; i++) {
      if (hw.slotBtnWakePending[i]) {
        hw.slotBtnWakePending[i] = false;
        pushLog("实体按键触发 " + gSlots[i].name + " (槽" + String(i + 1) + ") 智能唤醒");
        enqueueWakeSlot(i);
      }
    }

    // 拾取微动新插设备识别请求
    for (int i = 0; i < 6; i++) {
      if (hw.insertIdentifyPending[i]) {
        hw.insertIdentifyPending[i] = false;
        enqueueIdentifySlot(i);
      }
    }

    // 按 FIFO 找 id 最小的 queued 任务
    int nextIdx = -1;
    uint32_t minId = UINT32_MAX;
    for (uint8_t i = 0; i < MAX_JOBS; i++) {
      if (jobs[i].type != JOB_NONE && jobs[i].status == "queued" && jobs[i].id < minId) {
        minId = jobs[i].id;
        nextIdx = i;
      }
    }
    if (nextIdx < 0) return;

    WakeJob& job = jobs[nextIdx];
    busy = true;
    job.status = "running";
    job.updatedMs = millis();

    switch (job.type) {
      case JOB_WAKE_SSID:
        runWakeBySsidJob(job, hw);
        break;
      case JOB_WAKE_SLOT: {
        gSlots[job.slotIdx].waking = true;
        hw.updateLeds();
        bool ok = smartWakeSlot((uint8_t)job.slotIdx, hw);
        gSlots[job.slotIdx].waking = false;
        hw.updateLeds();
        job.resultSlotId = job.slotIdx + 1;
        job.resultRssi = gSlots[job.slotIdx].rssi;
        job.status = ok ? "woke" : "failed";
        job.message = gSlots[job.slotIdx].lastEvent;
        break;
      }
      case JOB_WAKE_ALL:
        wakeAllPresent(hw);
        job.status = "done";
        job.message = "全槽智能开机完成";
        break;
      case JOB_DISCOVER_ALL:
        runDiscoverAllJob(job, hw);
        break;
      case JOB_IDENTIFY_SLOT:
        runIdentifyInsertedSlot((uint8_t)job.slotIdx, job, hw);
        break;
      case JOB_BATTERY_SLOT: {
        int pct = pollHiLinkBattery((uint8_t)job.slotIdx, hw);
        job.resultSlotId = job.slotIdx + 1;
        job.status = (pct >= 0) ? "done" : "failed";
        job.message = (pct >= 0) ? ("电量 " + String(pct) + "%") : gSlots[job.slotIdx].lastEvent;
        break;
      }
      default:
        job.status = "failed";
        break;
    }

    job.updatedMs = millis();
    busy = false;
  }

  // 每循环调用：检查 DS3231 定时计划 + 后台非阻塞异步 SSID 扫描 (每 2 分钟)
  void tick(HardwareCtrl& hw) {
    DateTime now = currentTime();
    uint8_t dowBit = (now.dayOfTheWeek() == 0) ? 6 : (now.dayOfTheWeek() - 1);
    int minuteKey = now.hour() * 60 + now.minute();

    if (minuteKey != lastTriggerMinute) {
      lastTriggerMinute = minuteKey;
      // 1. 优先执行按「场站 SSID / 全部场站」配置的定时计划（随身 Wi-Fi 可任意插槽）
      for (uint8_t k = 0; k < gScheduleCount; k++) {
        const auto& sc = gSchedules[k];
        if (!sc.enabled) continue;
        if (((sc.daysMask >> dowBit) & 1) && sc.hour == now.hour() && sc.minute == now.minute()) {
          if (sc.allStations || sc.ssidCount == 0) {
            pushLog("定时触发 全部场站唤醒 (" + (sc.label.length() ? sc.label : nowString()) + ")");
            enqueueWakeAll();
          } else {
            for (uint8_t s = 0; s < sc.ssidCount; s++) {
              int pIdx = findProfileBySsid(sc.ssids[s]);
              String pname = (pIdx >= 0) ? gProfiles[pIdx].name : sc.ssids[s];
              String ppass = (pIdx >= 0) ? gProfiles[pIdx].wifiPass : "";
              pushLog("定时触发 场站 " + pname + " (" + sc.ssids[s] + ")");
              enqueueWakeBySsid(sc.ssids[s], pname, ppass, true, false);
            }
          }
        }
      }
      // 2. 兼容旧版按槽位绑定的定时任务
      for (int i = 0; i < 6; i++) {
        for (int j = 0; j < gSlots[i].scheduleCount; j++) {
          const auto& job = gSlots[i].schedules[j];
          if (!job.enabled) continue;
          if (((job.daysMask >> dowBit) & 1) && job.hour == now.hour() && job.minute == now.minute()) {
            pushLog("定时触发 槽" + String(i + 1) + " [" + job.action + "]");
            if (job.action == "smart_wake") {
              enqueueWakeSlot(i);
            } else if (job.action == "wake_short") {
              hw.pressSlot(i, false);
              gSlots[i].lastEvent = "定时短按";
            } else if (job.action == "power_on_long") {
              hw.pressSlot(i, true);
              gSlots[i].lastEvent = "定时长按";
            }
          }
        }
      }
    }

    if (busy) return;
    if (asyncScanning) {
      int st = WiFi.scanComplete();
      if (st >= 0) {
        asyncScanning = false;
        applyScanResults(st, hw);
      } else if (st == WIFI_SCAN_FAILED) {
        asyncScanning = false;
      }
    } else if (millis() - lastAutoScanMs >= 120000UL) {
      lastAutoScanMs = millis();
      if (WiFi.scanNetworks(true, false) == WIFI_SCAN_RUNNING) {
        asyncScanning = true;
      }
    }
  }
};
