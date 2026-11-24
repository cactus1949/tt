#pragma once
#include <WiFi.h>
#include <HTTPClient.h>
#include <RTClib.h>
#include <time.h>
#include "config.h"
#include "hardware.h"

class SmartWakeEngine {
public:
  RTC_DS3231 rtc;
  bool rtcOk = false;
  int lastTriggerMinute = -1;
  uint32_t lastAutoScanMs = 0;
  bool asyncScanning = false;

  // 非阻塞任务队列：HTTP 请求先秒回 200，再在主循环安全执行 (防止 Wi-Fi 切换或 3 分钟全槽唤醒卡死 HTTP 与欠压保护!)
  bool   queuedWakeAll = false;
  int8_t queuedWakeSlot = -1;
  int8_t queuedBattSlot = -1;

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
    for (int i = 0; i < 6; i++) {
      for (int j = 0; j < gSlots[i].scheduleCount; j++) {
        const auto& job = gSlots[i].schedules[j];
        if (!job.enabled) continue;
        int jm = job.hour * 60 + job.minute;
        int diff = (jm >= nowMin) ? (jm - nowMin) : (jm + 1440 - nowMin);
        if (diff < bestDiff) {
          bestDiff = diff;
          char b[12];
          snprintf(b, sizeof(b), "%02d:%02d", job.hour, job.minute);
          bestStr = String(b);
        }
      }
    }
    return bestStr;
  }

  // 安全等待：等待期间持续运行硬件电压与 INA3221 电流保护，绝不冻结系统！
  void safeWait(uint32_t ms, HardwareCtrl& hw) {
    uint32_t t0 = millis();
    while (millis() - t0 < ms) {
      hw.tick();
      delay(50);
    }
  }

  void applyScanResults(int n, HardwareCtrl& hw) {
    for (int i = 0; i < 6; i++) {
      gSlots[i].wifiOnline = false;
      gSlots[i].rssi = -127;
    }
    if (n > 0) {
      for (int k = 0; k < n; k++) {
        String found = WiFi.SSID(k);
        int32_t rssi = WiFi.RSSI(k);
        for (int i = 0; i < 6; i++) {
          if (gSlots[i].ssid.length() > 0 && found == gSlots[i].ssid) {
            gSlots[i].wifiOnline = true;
            gSlots[i].rssi = rssi;
          }
        }
      }
    }
    WiFi.scanDelete();
    hw.updateLeds();
  }

  // 主动同步扫描 (用于唤醒闭环确认与手动扫描按钮)
  int scanSSIDs(HardwareCtrl& hw) {
    asyncScanning = false;
    int n = WiFi.scanNetworks(false, false);
    applyScanResults(n, hw);
    return n;
  }

  // 核心闭环智能开机：先扫 SSID -> 已在线跳过 -> 离线短按 -> 复扫 -> 仍离线长按冷启 -> 终扫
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
        s.lastEvent = "已在线(跳过)";
        pushLog(s.name + " (" + s.ssid + ") 已在线，跳过按压");
        return true;
      }
    }

    s.lastEvent = "短按唤醒中";
    pushLog(s.name + " 离线 -> 执行短按唤醒");
    hw.pressSlot(idx, false);
    if (s.ssid.length() == 0) {
      s.lastEvent = "短按完成(无SSID)";
      return true;
    }
    safeWait(WAKE_SHORT_WAIT_MS, hw);
    scanSSIDs(hw);
    if (s.wifiOnline) {
      s.lastEvent = "短按唤醒成功";
      pushLog(s.name + " 复扫上线 (" + String(s.rssi) + " dBm)");
      return true;
    }

    s.lastEvent = "长按冷启中";
    pushLog(s.name + " 仍离线 -> 执行长按 3.2s 冷启动");
    hw.pressSlot(idx, true);
    safeWait(WAKE_LONG_WAIT_MS, hw);
    scanSSIDs(hw);
    if (s.wifiOnline) {
      s.lastEvent = "长按开机成功";
      pushLog(s.name + " 冷启动上线成功 (" + String(s.rssi) + " dBm)");
      return true;
    }

    s.fault = true;
    s.lastEvent = "唤醒失败(离线)";
    pushLog("警告：" + s.name + " 短按+长按后仍未搜到 " + s.ssid);
    hw.updateLeds();
    return false;
  }

  // 读取华为随行 WiFi HiLink API (先请求 /api/webserver/SesTokInfo 拿 SessionID Cookie，兼容新旧固件!)
  int pollHiLinkBattery(uint8_t idx, HardwareCtrl& hw) {
    if (idx >= 6) return -1;
    SlotState& s = gSlots[idx];
    if (!s.present || s.ssid.length() == 0) return -1;
    s.lastEvent = "连接读电量中...";
    pushLog(s.name + " 正在临时连接 " + s.ssid + " 读取 HiLink 电量...");

    WiFi.disconnect(false);
    WiFi.begin(s.ssid.c_str(), s.wifiPass.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 7000) {
      hw.tick();
      delay(150);
    }

    int pct = -1;
    if (WiFi.status() == WL_CONNECTED) {
      String sesCookie = "";
      {
        HTTPClient httpTok;
        httpTok.setTimeout(2500);
        httpTok.begin("http://192.168.8.1/api/webserver/SesTokInfo");
        if (httpTok.GET() == 200) {
          String tokXml = httpTok.getString();
          int s1 = tokXml.indexOf("<SesInfo>");
          int s2 = tokXml.indexOf("</SesInfo>");
          if (s1 >= 0 && s2 > s1) {
            sesCookie = tokXml.substring(s1 + 9, s2);
          }
        }
        httpTok.end();
      }

      HTTPClient http;
      http.setTimeout(2500);
      http.begin("http://192.168.8.1/api/monitoring/status");
      if (sesCookie.length() > 0) http.addHeader("Cookie", sesCookie);
      int code = http.GET();
      if (code == 200) {
        String xml = http.getString();
        int p1 = xml.indexOf("<BatteryPercent>");
        int p2 = xml.indexOf("</BatteryPercent>");
        if (p1 >= 0 && p2 > p1) {
          pct = constrain(xml.substring(p1 + 16, p2).toInt(), 0, 100);
          s.batteryPct = (int8_t)pct;
          s.wifiOnline = true;
          s.lastEvent = "电量 " + String(pct) + "%";
          pushLog(s.name + " HiLink 真实电量: " + String(pct) + "%");
          if (s.charging && pct >= gCfg.chargeCutoffPct) {
            hw.setCharge(idx, false);
            s.lastEvent = "达" + String(pct) + "%已断电";
            pushLog(s.name + " 电量达 " + String(pct) + "% (>= " + String(gCfg.chargeCutoffPct) + "%)，已自动断电防鼓包");
          } else if (!s.charging && pct <= gCfg.lowBattChargePct) {
            hw.setCharge(idx, true, 90);
            pushLog(s.name + " 电量偏低 (" + String(pct) + "%)，已自动开启补电");
          }
        } else {
          s.lastEvent = "HiLink解析失败";
          pushLog(s.name + " HiLink 响应未含 BatteryPercent (可能需登录鉴权)");
        }
      } else {
        s.lastEvent = "HiLink HTTP " + String(code);
        pushLog(s.name + " 访问 192.168.8.1 失败 (HTTP " + String(code) + ")");
      }
      http.end();
    } else {
      s.lastEvent = "Wi-Fi连接失败";
      pushLog(s.name + " 无法连接 " + s.ssid + "（请确认已开机且已填随身 Wi-Fi 密码）");
    }

    // 切回主路由器 Wi-Fi 并短暂等待恢复局域网连接
    if (gCfg.wifiSsid.length() > 0) {
      WiFi.disconnect(false);
      WiFi.begin(gCfg.wifiSsid.c_str(), gCfg.wifiPass.c_str());
      uint32_t tr = millis();
      while (WiFi.status() != WL_CONNECTED && millis() - tr < 5000) {
        hw.tick();
        delay(150);
      }
    }
    return pct;
  }

  void wakeAllPresent(HardwareCtrl& hw) {
    pushLog("开始一键全槽智能闭环开机...");
    for (int i = 0; i < 6; i++) {
      if (gSlots[i].present) smartWakeSlot(i, hw);
    }
    pushLog("全槽智能闭环开机流程结束");
  }

  void processQueue(HardwareCtrl& hw) {
    if (queuedWakeAll) {
      queuedWakeAll = false;
      wakeAllPresent(hw);
    }
    if (queuedWakeSlot >= 0 && queuedWakeSlot < 6) {
      uint8_t idx = (uint8_t)queuedWakeSlot;
      queuedWakeSlot = -1;
      smartWakeSlot(idx, hw);
    }
    if (queuedBattSlot >= 0 && queuedBattSlot < 6) {
      uint8_t idx = (uint8_t)queuedBattSlot;
      queuedBattSlot = -1;
      pollHiLinkBattery(idx, hw);
    }
  }

  // 每循环调用：检查 RTC 定时计划 + 后台非阻塞异步 SSID 扫描 (每 2 分钟，不卡顿网页与 AP!)
  void tick(HardwareCtrl& hw) {
    DateTime now = currentTime();
    uint8_t dowBit = (now.dayOfTheWeek() == 0) ? 6 : (now.dayOfTheWeek() - 1);
    int minuteKey = now.hour() * 60 + now.minute();

    if (minuteKey != lastTriggerMinute) {
      lastTriggerMinute = minuteKey;
      for (int i = 0; i < 6; i++) {
        for (int j = 0; j < gSlots[i].scheduleCount; j++) {
          const auto& job = gSlots[i].schedules[j];
          if (!job.enabled) continue;
          if (((job.daysMask >> dowBit) & 1) && job.hour == now.hour() && job.minute == now.minute()) {
            pushLog("定时触发 " + gSlots[i].name + " [" + job.action + "]");
            if (job.action == "smart_wake") {
              smartWakeSlot(i, hw);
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
