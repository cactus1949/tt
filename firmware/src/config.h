#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>
#include <LittleFS.h>

constexpr const char* FW_VERSION = "5.0";

// ======================== 硬件引脚定义 (ESP32-WROOM-32 30Pin) ========================
// I2C 总线共享 (所有逻辑 VCC 必须接 3.3V，严禁接 5V！)：
// PCA9685 (0x40) + INA3221 #1 (0x41) + INA3221 #2 (0x42) + DS3231 RTC (0x68) + 0.96" SSD1306 OLED (0x3C)
constexpr uint8_t PIN_I2C_SDA     = 21;
constexpr uint8_t PIN_I2C_SCL     = 22;

// PCA9685 OE 输出使能引脚 (硬件接 10k 上拉至 3.3V，启动保持高电平，彻底消除舵机上电抖动误按！)
constexpr uint8_t PIN_PCA_OE      = 5;

// 6 槽微动开关 (内部上拉，设备落座拉低接地)
constexpr uint8_t PIN_PRESENCE[6] = {32, 33, 25, 26, 27, 14};

// 6 槽 MOS 充电开关 (3.3V 高电平导通；经 LR7843 光耦隔离模块 + 2A PPTC！)
constexpr uint8_t PIN_CHARGE[6]   = {4, 16, 17, 18, 19, 23};

// 前面板 6 颗 WS2812B 状态灯 (串 330Ω，兼容旧版；新版优先使用前盖 MCP23017 0x20 驱动 6 颗 HL12C 3V 绿灯按键!)
constexpr uint8_t PIN_LED_DATA    = 13;
constexpr uint8_t MCP23017_ADDR   = 0x20;  // 前盖 I2C 16路扩展: GPA0..5=6键输入(上拉低有效), GPB0..5=6路3V绿灯(低有效)

// 5V 母线电压监测 (100kΩ / 33kΩ 分压进 GPIO34)
constexpr uint8_t PIN_BUS_ADC     = 34;

// 顶面多功能实体按钮 PBS-110 (GPIO35 无内部上拉，必须外接 10kΩ 上拉电阻至 3.3V，按下接地！)
constexpr uint8_t PIN_UI_BTN      = 35;

// 安全阈值与动作时序
constexpr float    BUS_VOLT_MIN         = 4.75f;  // 低于 4.75V 自动卸载最后一路充电
constexpr uint32_t SHORT_PRESS_MS       = 550;    // 短按唤醒时长
constexpr uint32_t LONG_PRESS_MS        = 3200;   // 长按冷启动开机时长
constexpr uint32_t WAKE_SHORT_WAIT_MS   = 8000;   // 短按后等待 Wi-Fi 广播时长
constexpr uint32_t WAKE_LONG_WAIT_MS    = 18000;  // 长按冷启后等待 Wi-Fi 广播时长
constexpr uint32_t DEBOUNCE_MS          = 300;    // 微动去抖
constexpr int32_t  NEAR_RSSI_THRESHOLD  = -62;    // 槽内近场随身 Wi-Fi 判定阈值 (dBm)
constexpr uint8_t  MAX_PROFILES         = 12;     // 最多缓存 12 个场站 Wi-Fi 档案 (与槽位解耦)
constexpr uint8_t  MAX_SCHEDULES        = 8;      // 最多保存 8 条按场站/全站触发的离线定时计划

// ======================== 数据结构 ========================
struct ScheduleJob {
  bool    enabled = true;
  uint8_t daysMask = 0b0011111;  // bit0=周一 ... bit6=周日
  uint8_t hour = 8;
  uint8_t minute = 0;
  String  action = "smart_wake"; // smart_wake | wake_short | power_on_long
};

// 业务级定时计划：直接面向「场站 SSID」或「全部场站」，与物理槽位彻底解耦，随身 Wi-Fi 可任意插拔！
struct StationSchedule {
  bool    enabled = true;
  uint8_t daysMask = 0b0011111;
  uint8_t hour = 8;
  uint8_t minute = 0;
  String  action = "smart_wake";
  String  label = "";
  bool    allStations = true;
  uint8_t ssidCount = 0;
  String  ssids[6];
};

// 业务档案：由 EXE / H5 同步，与物理槽位解耦，实现「随手插哪个槽都能自动认出是谁」
struct KnownProfile {
  String name;      // 场站名称，如 "场站一"
  String ssid;      // 对应随身 Wi-Fi SSID
  String wifiPass;  // 对应 Wi-Fi 密码 (供 HiLink 读电量/充电脉冲认槽)
};

struct SlotState {
  uint8_t  id = 1;                   // 1..6
  String   name;                     // 展示名称 (动态认槽后自动同步对应场站名，默认 "槽1".."槽6")
  String   ssid;                     // 当前识别/绑定的随身 Wi-Fi SSID
  String   wifiPass = "";            // 当前槽位随身 Wi-Fi 密码
  bool     ssidVerified = false;     // 自上次落座以来是否已实测确认该 SSID 属于本槽
  bool     manualBind = false;       // 是否用户手动锁定槽位 (即使锁定，实测冲突时也会自动纠正)
  bool     present = false;          // 微动在位
  bool     wifiOnline = false;       // 最近一次扫描是否发现该 SSID
  int32_t  rssi = -127;              // 信号强度
  int8_t   batteryPct = -1;          // HiLink API 真实电量百分比 (-1=未读取, 0..100)
  float    chargeMa = 0.0f;          // INA3221 实时充电电流 (mA)
  String   chargeStage = "待机";     // 待机 | 未起充/已满 | 快充(<80%) | 涓流(80-99%) | 已充满
  bool     charging = false;         // MOS 充电中
  bool     hadChargeCurrent = false; // 本次充电是否曾起充 (>=60mA)
  uint8_t  lowCurrentTicks = 0;      // 连续低电流计数 (秒)
  uint32_t chargeEndMs = 0;          // 自动断电时间戳
  uint32_t chargeStartMs = 0;        // 用于掉压时优先卸载最后开启的一路
  bool     pressing = false;         // 舵机正在动作
  bool     waking = false;           // 正在唤醒并等待 Wi-Fi 广播确认 (驱动 HL12C 绿灯闪烁)
  bool     fault = false;            // 故障标记
  String   lastEvent = "待机";
  int      restDeg = 10;             // 舵机收起角度 (0..180；支持 restDeg > pressDeg 双向舵机)
  int      pressDeg = 106;           // 舵机按下角度 (0..180)
  uint8_t  scheduleCount = 0;
  ScheduleJob schedules[4];
};

struct SystemConfig {
  String   wifiSsid = "";             // 路由器 Wi-Fi (留空则开启 AP 模式 WifiRack-Setup)
  String   wifiPass = "";
  String   apiToken = "wifirack-1234";
  uint8_t  maxConcurrentCharge = 6;   // 5.2V 15A/18A 电源支持 6 槽全并发满速充
  uint16_t onInsertChargeMin = 30;
  uint8_t  chargeCutoffPct = 90;      // 浅充防鼓包截止电量
  uint8_t  lowBattChargePct = 30;     // 低电量自动补电阈值
  uint16_t cooldownSec = 30;
  uint8_t  maxPressPerHour = 6;
  int32_t  tzOffsetSec = 8 * 3600;    // UTC+8 北京时间
  bool     autoDiscoverOnInsert = true; // 新设备落座时自动识别 SSID
};

extern SlotState       gSlots[6];
extern SystemConfig    gCfg;
extern KnownProfile    gProfiles[MAX_PROFILES];
extern uint8_t         gProfileCount;
extern StationSchedule gSchedules[MAX_SCHEDULES];
extern uint8_t         gScheduleCount;
extern String          gLogs[24];
extern uint8_t         gLogHead;

inline void pushLog(const String& msg) {
  Serial.println("[LOG] " + msg);
  gLogs[gLogHead] = msg;
  gLogHead = (gLogHead + 1) % 24;
}

inline int findProfileBySsid(const String& ssid) {
  if (ssid.length() == 0) return -1;
  for (uint8_t i = 0; i < gProfileCount; i++) {
    if (gProfiles[i].ssid == ssid) return (int)i;
  }
  return -1;
}

inline int findProfileByName(const String& name) {
  if (name.length() == 0) return -1;
  for (uint8_t i = 0; i < gProfileCount; i++) {
    if (gProfiles[i].name == name) return (int)i;
  }
  return -1;
}

inline void upsertProfile(const String& name, const String& ssid, const String& pass) {
  if (ssid.length() == 0) return;
  int idx = findProfileBySsid(ssid);
  if (idx >= 0) {
    if (name.length() > 0) gProfiles[idx].name = name;
    if (pass.length() > 0) gProfiles[idx].wifiPass = pass;
    return;
  }
  if (gProfileCount < MAX_PROFILES) {
    gProfiles[gProfileCount++] = { name.length() > 0 ? name : ssid, ssid, pass };
  }
}

// 当某槽位识别出 SSID 后，自动从已同步场站档案回填场站名和密码，并清除其他槽位的冲突绑定
inline void bindSlotSsid(uint8_t slotIdx, const String& ssid, bool verified, bool manual = false) {
  if (slotIdx >= 6) return;
  if (ssid.length() > 0) {
    for (int i = 0; i < 6; i++) {
      if (i != slotIdx && gSlots[i].ssid == ssid) {
        gSlots[i].ssid = "";
        gSlots[i].wifiPass = "";
        gSlots[i].ssidVerified = false;
        gSlots[i].manualBind = false;
        gSlots[i].name = "槽" + String(i + 1);
      }
    }
  }
  gSlots[slotIdx].ssid = ssid;
  gSlots[slotIdx].ssidVerified = verified;
  if (manual) gSlots[slotIdx].manualBind = true;
  int pIdx = findProfileBySsid(ssid);
  if (pIdx >= 0) {
    if (gProfiles[pIdx].name.length() > 0) gSlots[slotIdx].name = gProfiles[pIdx].name;
    if (gProfiles[pIdx].wifiPass.length() > 0) gSlots[slotIdx].wifiPass = gProfiles[pIdx].wifiPass;
  } else if (ssid.length() == 0) {
    gSlots[slotIdx].name = "槽" + String(slotIdx + 1);
  }
}

inline void initDefaultState() {
  gProfileCount = 0;
  gScheduleCount = 0;
  for (int i = 0; i < 6; i++) {
    gSlots[i].id = i + 1;
    gSlots[i].name = "槽" + String(i + 1);
    gSlots[i].ssid = "";
    gSlots[i].ssidVerified = false;
    gSlots[i].manualBind = false;
    gSlots[i].restDeg = 10;
    gSlots[i].pressDeg = 106;
    gSlots[i].scheduleCount = 0;
  }
}

inline bool saveConfigToFS() {
  JsonDocument doc;
  doc["wifiSsid"] = gCfg.wifiSsid;
  doc["wifiPass"] = gCfg.wifiPass;
  doc["apiToken"] = gCfg.apiToken;
  doc["maxConcurrent"] = gCfg.maxConcurrentCharge;
  doc["onInsertMin"] = gCfg.onInsertChargeMin;
  doc["chargeCutoffPct"] = gCfg.chargeCutoffPct;
  doc["lowBattChargePct"] = gCfg.lowBattChargePct;
  doc["cooldownSec"] = gCfg.cooldownSec;
  doc["maxPressPerHour"] = gCfg.maxPressPerHour;
  doc["tzOffsetSec"] = gCfg.tzOffsetSec;
  doc["autoDiscoverOnInsert"] = gCfg.autoDiscoverOnInsert;

  JsonArray parr = doc["profiles"].to<JsonArray>();
  for (uint8_t i = 0; i < gProfileCount; i++) {
    JsonObject po = parr.add<JsonObject>();
    po["name"] = gProfiles[i].name;
    po["ssid"] = gProfiles[i].ssid;
    po["wifiPass"] = gProfiles[i].wifiPass;
  }

  JsonArray sarr = doc["schedules"].to<JsonArray>();
  for (uint8_t i = 0; i < gScheduleCount; i++) {
    JsonObject so = sarr.add<JsonObject>();
    so["en"] = gSchedules[i].enabled;
    so["days"] = gSchedules[i].daysMask;
    so["h"] = gSchedules[i].hour;
    so["m"] = gSchedules[i].minute;
    so["act"] = gSchedules[i].action;
    so["label"] = gSchedules[i].label;
    so["allStations"] = gSchedules[i].allStations;
    JsonArray sa = so["ssids"].to<JsonArray>();
    for (uint8_t k = 0; k < gSchedules[i].ssidCount; k++) {
      sa.add(gSchedules[i].ssids[k]);
    }
  }

  JsonArray arr = doc["slots"].to<JsonArray>();
  for (int i = 0; i < 6; i++) {
    JsonObject o = arr.add<JsonObject>();
    o["name"] = gSlots[i].name;
    o["ssid"] = gSlots[i].ssid;
    o["wifiPass"] = gSlots[i].wifiPass;
    o["manualBind"] = gSlots[i].manualBind;
    o["restDeg"] = gSlots[i].restDeg;
    o["pressDeg"] = gSlots[i].pressDeg;
    JsonArray sj = o["schedules"].to<JsonArray>();
    for (int j = 0; j < gSlots[i].scheduleCount; j++) {
      JsonObject job = sj.add<JsonObject>();
      job["en"] = gSlots[i].schedules[j].enabled;
      job["days"] = gSlots[i].schedules[j].daysMask;
      job["h"] = gSlots[i].schedules[j].hour;
      job["m"] = gSlots[i].schedules[j].minute;
      job["act"] = gSlots[i].schedules[j].action;
    }
  }
  File f = LittleFS.open("/config.json", "w");
  if (!f) return false;
  serializeJson(doc, f);
  f.close();
  return true;
}

inline bool loadConfigFromFS() {
  if (!LittleFS.exists("/config.json")) return false;
  File f = LittleFS.open("/config.json", "r");
  if (!f) return false;
  JsonDocument doc;
  if (deserializeJson(doc, f)) { f.close(); return false; }
  f.close();
  gCfg.wifiSsid = doc["wifiSsid"] | "";
  gCfg.wifiPass = doc["wifiPass"] | "";
  gCfg.apiToken = doc["apiToken"] | "wifirack-1234";
  gCfg.maxConcurrentCharge = constrain((int)(doc["maxConcurrent"] | 6), 1, 6);
  gCfg.onInsertChargeMin = constrain((int)(doc["onInsertMin"] | 30), 0, 180);
  gCfg.chargeCutoffPct = constrain((int)(doc["chargeCutoffPct"] | 90), 60, 100);
  gCfg.lowBattChargePct = constrain((int)(doc["lowBattChargePct"] | 30), 5, 70);
  gCfg.cooldownSec = doc["cooldownSec"] | 30;
  gCfg.maxPressPerHour = doc["maxPressPerHour"] | 6;
  gCfg.tzOffsetSec = doc["tzOffsetSec"] | (8 * 3600);
  gCfg.autoDiscoverOnInsert = doc["autoDiscoverOnInsert"] | true;

  gProfileCount = 0;
  JsonArray parr = doc["profiles"];
  for (uint8_t i = 0; i < (uint8_t)parr.size() && gProfileCount < MAX_PROFILES; i++) {
    String ssid = parr[i]["ssid"] | "";
    if (ssid.length() == 0) continue;
    gProfiles[gProfileCount++] = {
      String(parr[i]["name"] | ssid),
      ssid,
      String(parr[i]["wifiPass"] | "")
    };
  }

  gScheduleCount = 0;
  JsonArray sarr = doc["schedules"];
  for (uint8_t i = 0; i < (uint8_t)sarr.size() && gScheduleCount < MAX_SCHEDULES; i++) {
    StationSchedule& sc = gSchedules[gScheduleCount++];
    sc.enabled = sarr[i]["en"] | false;
    sc.daysMask = sarr[i]["days"] | 0b0011111;
    sc.hour = constrain((int)(sarr[i]["h"] | 8), 0, 23);
    sc.minute = constrain((int)(sarr[i]["m"] | 0), 0, 59);
    sc.action = String(sarr[i]["act"] | "smart_wake");
    sc.label = String(sarr[i]["label"] | "");
    sc.allStations = sarr[i]["allStations"] | true;
    sc.ssidCount = 0;
    JsonArray sa = sarr[i]["ssids"];
    for (JsonVariant v : sa) {
      if (sc.ssidCount >= 6) break;
      String s = v.as<String>();
      s.trim();
      if (s.length() > 0) sc.ssids[sc.ssidCount++] = s;
    }
  }

  JsonArray arr = doc["slots"];
  for (int i = 0; i < 6 && i < (int)arr.size(); i++) {
    gSlots[i].name = arr[i]["name"] | ("槽" + String(i + 1));
    gSlots[i].ssid = arr[i]["ssid"] | "";
    gSlots[i].wifiPass = arr[i]["wifiPass"] | "";
    gSlots[i].manualBind = arr[i]["manualBind"] | false;
    gSlots[i].ssidVerified = false; // 每次重启重新验证，防止断电期间换槽
    gSlots[i].restDeg = constrain((int)(arr[i]["restDeg"] | 10), 0, 180);
    gSlots[i].pressDeg = constrain((int)(arr[i]["pressDeg"] | 106), 0, 180);
    JsonArray sj = arr[i]["schedules"];
    gSlots[i].scheduleCount = min((int)sj.size(), 4);
    for (int j = 0; j < gSlots[i].scheduleCount; j++) {
      gSlots[i].schedules[j].enabled = sj[j]["en"] | false;
      gSlots[i].schedules[j].daysMask = sj[j]["days"] | 0b0011111;
      gSlots[i].schedules[j].hour = sj[j]["h"] | 8;
      gSlots[i].schedules[j].minute = sj[j]["m"] | 0;
      gSlots[i].schedules[j].action = sj[j]["act"] | "smart_wake";
    }
  }
  return true;
}
