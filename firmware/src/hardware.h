#pragma once
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <FastLED.h>
#include "config.h"

class HardwareCtrl {
public:
  Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
  CRGB leds[6];
  float busVolts = 5.10f;
  bool inaOk[2] = {false, false}; // 2× INA3221: 0x41 (槽 1-3) & 0x42 (槽 4-6)
  bool mcpOk = false;             // 前盖 MCP23017 (0x20): GPA0..5=6×HL12C按键, GPB0..5=6×3V绿灯
  bool insertIdentifyPending[6] = {false, false, false, false, false, false};
  bool slotBtnWakePending[6] = {false, false, false, false, false, false};

  void snapshotChargePins(bool out[6]) const {
    for (int i = 0; i < 6; i++) out[i] = gSlots[i].charging;
  }

  void setRawChargePin(uint8_t idx, bool on) {
    if (idx >= 6) return;
    digitalWrite(PIN_CHARGE[idx], on ? HIGH : LOW);
  }

  void restoreChargePins(const bool saved[6]) {
    for (int i = 0; i < 6; i++) {
      digitalWrite(PIN_CHARGE[i], (saved[i] && gSlots[i].present) ? HIGH : LOW);
    }
    updateLeds();
  }

  bool probeI2C(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;
  }

  void initIna3221(uint8_t addr) {
    // 配置寄存器 0x00: 3 通道全开 + 16 次平均滤波 + 1.1ms 采样 + 连续模式 (0x7527)
    Wire.beginTransmission(addr);
    Wire.write((uint8_t)0x00);
    Wire.write((uint8_t)0x75);
    Wire.write((uint8_t)0x27);
    Wire.endTransmission();
  }

  bool mcpWriteReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MCP23017_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
  }

  uint8_t mcpReadReg(uint8_t reg, uint8_t fallback = 0xFF) {
    Wire.beginTransmission(MCP23017_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return fallback;
    if (Wire.requestFrom(MCP23017_ADDR, (uint8_t)1) != 1) return fallback;
    return Wire.read();
  }

  void initMcp23017() {
    // Port A (GPA0..5): 6 颗 HL12C 自复式按键输入，开启内部 100kΩ 上拉 (按下接地为 0)
    // Port B (GPB0..5): 6 颗 HL12C 3V 绿灯输出，低电平点亮、高电平熄灭 (LED+ 经 47Ω 接 3.3V)
    mcpWriteReg(0x00, 0xFF); // IODIRA = 全输入
    mcpWriteReg(0x0C, 0x3F); // GPPUA  = GPA0..5 内部上拉
    mcpWriteReg(0x01, 0x00); // IODIRB = 全输出
    mcpWriteReg(0x13, 0xFF); // GPIOB  = 初始全灭
    lastMcpLedMask = 0xFF;
  }

  void setMcpLedMask(uint8_t mask) {
    if (!mcpOk) return;
    if (mask != lastMcpLedMask) {
      lastMcpLedMask = mask;
      mcpWriteReg(0x13, mask);
    }
  }

  // 读取 INA3221 指定通道 (ch=0..2) 电流 (mA)，0.1Ω 采样电阻 -> 40µV/LSB -> 0.4mA/LSB
  float readIna3221Ma(uint8_t addr, uint8_t ch) {
    uint8_t reg = 0x01 + ch * 2;
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return 0.0f;
    if (Wire.requestFrom(addr, (uint8_t)2) != 2) return 0.0f;
    int16_t raw = ((int16_t)Wire.read() << 8) | Wire.read();
    raw >>= 3; // INA3221 低 3 位保留，bit3 = 40µV
    float ma = raw * 0.4f;
    return (ma > 0.0f) ? ma : 0.0f;
  }

  float totalChargeMa() const {
    float sum = 0.0f;
    for (int i = 0; i < 6; i++) {
      if (gSlots[i].charging) sum += gSlots[i].chargeMa;
    }
    return sum;
  }

  void sampleAllCurrents() {
    const uint8_t addrs[2] = {0x41, 0x42};
    uint32_t now = millis();
    for (int i = 0; i < 6; i++) {
      int chip = i / 3, ch = i % 3;
      SlotState& s = gSlots[i];
      if (!inaOk[chip]) {
        s.chargeMa = 0.0f;
        s.chargeStage = s.charging ? "充电中" : "待机";
        continue;
      }
      s.chargeMa = readIna3221Ma(addrs[chip], ch);
      if (!s.charging) {
        s.chargeStage = "待机";
        s.hadChargeCurrent = false;
        s.lowCurrentTicks = 0;
        continue;
      }

      uint32_t elapsed = now - s.chargeStartMs;
      if (s.chargeMa >= 60.0f) {
        s.hadChargeCurrent = true;
        s.lowCurrentTicks = 0;
        s.chargeStage = (s.chargeMa >= 750.0f) ? "快充(<80%)" : "涓流(80-99%)";
      } else if (s.hadChargeCurrent && elapsed > 60000UL) {
        // 已正常起充且运行超 1 分钟后电流跌破 60mA，连续 5 秒确认 -> 已充满自动断电防鼓包！(绝不误报虚接!)
        s.lowCurrentTicks++;
        if (s.lowCurrentTicks >= 5) {
          s.chargeStage = "已充满";
          s.fault = false;
          setCharge(i, false);
          s.lastEvent = "充满自动断电";
          pushLog(s.name + " 充电电流降至 " + String(s.chargeMa, 0) + "mA，已充满自动断电防鼓包");
        }
      } else if (!s.hadChargeCurrent && elapsed > 15000UL && s.chargeMa < 15.0f) {
        // 开充 15 秒从未起充 (<15mA)：可能本就满电或磁吸虚接 -> 安全断电并提示，避免 MOS 长期空挂！
        s.lowCurrentTicks++;
        if (s.lowCurrentTicks >= 3) {
          s.chargeStage = "未起充/已满";
          setCharge(i, false);
          s.fault = true;
          s.lastEvent = "未起充(已满或虚接)";
          pushLog(s.name + " 开充 15s 电流仅 " + String(s.chargeMa, 0) + "mA (已满或磁吸未吸合)，已安全断电");
        }
      } else {
        s.chargeStage = "起充检测中";
      }
    }
  }

  void begin() {
    // 1. 优先拉高 PCA9685 OE 引脚，确保上电瞬间全部舵机无 PWM、绝不抖动误按！
    pinMode(PIN_PCA_OE, OUTPUT);
    digitalWrite(PIN_PCA_OE, HIGH);

    for (int i = 0; i < 6; i++) {
      pinMode(PIN_PRESENCE[i], INPUT_PULLUP);
      pinMode(PIN_CHARGE[i], OUTPUT);
      digitalWrite(PIN_CHARGE[i], LOW);
      rawPresent[i] = (digitalRead(PIN_PRESENCE[i]) == LOW);
      gSlots[i].present = rawPresent[i];
      lastDebounceMs[i] = millis();
    }
    pinMode(PIN_UI_BTN, INPUT);
    analogReadResolution(12);

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    pwm.begin();
    pwm.setOscillatorFrequency(27000000);
    pwm.setPWMFreq(50);
    for (int i = 0; i < 6; i++) pwm.setPWM(i, 0, 0); // 全部通道关断 PWM
    delay(20);
    digitalWrite(PIN_PCA_OE, LOW); // 安全释放输出使能

    inaOk[0] = probeI2C(0x41);
    inaOk[1] = probeI2C(0x42);
    if (inaOk[0]) initIna3221(0x41);
    if (inaOk[1]) initIna3221(0x42);
    pushLog(String("INA3221 电流检测: #1(0x41)=") + (inaOk[0] ? "OK" : "未接") + " #2(0x42)=" + (inaOk[1] ? "OK" : "未接"));

    mcpOk = probeI2C(MCP23017_ADDR);
    if (mcpOk) initMcp23017();
    pushLog(String("MCP23017 前盖6键灯板(0x20)=") + (mcpOk ? "OK" : "未接"));

    FastLED.addLeds<WS2812B, PIN_LED_DATA, GRB>(leds, 6);
    FastLED.setBrightness(48);
    updateLeds();
  }

  uint16_t degToPulse(int deg) {
    deg = constrain(deg, 0, 180);
    // MG90S 50Hz: 500us (102) ~ 2500us (512)
    return map(deg, 0, 180, 102, 512);
  }

  void moveServoSmooth(uint8_t idx, int fromDeg, int toDeg, int stepDelayMs = 8) {
    int step = (toDeg >= fromDeg) ? 3 : -3;
    for (int d = fromDeg; (step > 0 ? d <= toDeg : d >= toDeg); d += step) {
      pwm.setPWM(idx, 0, degToPulse(d));
      delay(stepDelayMs);
    }
    pwm.setPWM(idx, 0, degToPulse(toDeg));
  }

  // 执行一次带防堵转自动断 PWM 的按压 (支持 restDeg < pressDeg 或 restDeg > pressDeg 双向舵机!)
  void pressSlot(uint8_t idx, bool isLong) {
    if (idx >= 6) return;
    SlotState& s = gSlots[idx];
    s.pressing = true;
    updateLeds();

    pwm.setPWM(idx, 0, degToPulse(s.restDeg));
    delay(120);
    moveServoSmooth(idx, s.restDeg, s.pressDeg, 6);
    uint32_t holdMs = isLong ? LONG_PRESS_MS : SHORT_PRESS_MS;
    uint32_t t0 = millis();
    while (millis() - t0 < holdMs) {
      delay(40);
      tick(); // 按压期间保持 5V 欠压与过流保护在线!
    }
    moveServoSmooth(idx, s.pressDeg, s.restDeg, 6);
    delay(150);

    // 动作完毕立即关闭该通道 PWM，零待机电流、零发热、零嗡鸣
    pwm.setPWM(idx, 0, 0);
    s.pressing = false;
    updateLeds();
  }

  void testCalibrate(uint8_t idx, int restDeg, int pressDeg) {
    if (idx >= 6) return;
    gSlots[idx].restDeg = constrain(restDeg, 0, 180);
    gSlots[idx].pressDeg = constrain(pressDeg, 0, 180);
    pressSlot(idx, false);
  }

  // 读取 5V 母线电压 (100k / 33k 分压，倍率约 4.03)
  float readBusVolts() {
    uint32_t sum = 0;
    for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(PIN_BUS_ADC);
    float vAdc = (sum / 8.0f) / 1000.0f;
    busVolts = vAdc * ((100.0f + 33.0f) / 33.0f);
    return busVolts;
  }

  uint8_t activeChargeCount() {
    uint8_t n = 0;
    for (int i = 0; i < 6; i++) if (gSlots[i].charging) n++;
    return n;
  }

  bool setCharge(uint8_t idx, bool on, uint16_t minutes = 30) {
    if (idx >= 6) return false;
    SlotState& s = gSlots[idx];
    if (!on) {
      digitalWrite(PIN_CHARGE[idx], LOW);
      s.charging = false;
      s.hadChargeCurrent = false;
      s.lowCurrentTicks = 0;
      s.chargeEndMs = 0;
      updateLeds();
      return true;
    }
    if (!s.present) {
      pushLog(s.name + " 空槽，拒绝供电");
      return false;
    }
    if (!s.charging && activeChargeCount() >= gCfg.maxConcurrentCharge) {
      pushLog(s.name + " 并发充电数已达上限(" + String(gCfg.maxConcurrentCharge) + ")");
      return false;
    }
    digitalWrite(PIN_CHARGE[idx], HIGH);
    s.charging = true;
    s.fault = false;
    s.hadChargeCurrent = false;
    s.lowCurrentTicks = 0;
    s.chargeStage = "起充检测中";
    s.chargeStartMs = millis();
    s.chargeEndMs = (minutes > 0) ? (millis() + (uint32_t)minutes * 60000UL) : 0;
    pushLog(s.name + " 开启磁吸充电 " + String(minutes) + " 分钟");
    updateLeds();
    return true;
  }

  // 主循环周期性巡检：微动去抖（拔出 20ms 秒断电防磁吸拉弧 + 落座 600ms 稳吸再上电）+ 充电定时 + 母线欠压保护 + INA3221 电流保护
  void tick() {
    uint32_t now = millis();
    for (int i = 0; i < 6; i++) {
      bool cur = (digitalRead(PIN_PRESENCE[i]) == LOW);
      if (cur != rawPresent[i]) {
        rawPresent[i] = cur;
        lastDebounceMs[i] = now;
      }
      // 防磁吸热拔出拉弧：只要微动抬起超过 20ms 且当前正在充电，立刻先关断 LR7843 MOS（先断电、后离触点！）
      if (!cur && gSlots[i].charging && (now - lastDebounceMs[i]) >= 20) {
        setCharge(i, false);
        gSlots[i].lastEvent = "拔出瞬断防拉弧";
      }
      uint32_t reqDebounce = cur ? 600UL : DEBOUNCE_MS;
      if ((now - lastDebounceMs[i]) >= reqDebounce && cur != gSlots[i].present) {
        gSlots[i].present = cur;
        if (cur) {
          gSlots[i].fault = false;
          gSlots[i].ssidVerified = false;
          gSlots[i].lastEvent = "已磁吸落座";
          pushLog(gSlots[i].name + " 磁吸落座");
          if (gCfg.onInsertChargeMin > 0) setCharge(i, true, gCfg.onInsertChargeMin);
          if (gCfg.autoDiscoverOnInsert) insertIdentifyPending[i] = true;
        } else {
          setCharge(i, false);
          insertIdentifyPending[i] = false;
          gSlots[i].wifiOnline = false;
          gSlots[i].ssidVerified = false;
          gSlots[i].batteryPct = -1;
          gSlots[i].chargeMa = 0.0f;
          if (!gSlots[i].manualBind) {
            gSlots[i].ssid = "";
            gSlots[i].wifiPass = "";
            gSlots[i].name = "槽" + String(i + 1);
          }
          gSlots[i].lastEvent = "已拔出";
          pushLog("槽" + String(i + 1) + " 已拔出");
        }
        updateLeds();
      }
      if (gSlots[i].charging && gSlots[i].chargeEndMs > 0 && (int32_t)(now - gSlots[i].chargeEndMs) >= 0) {
        setCharge(i, false);
        gSlots[i].lastEvent = "定时充电结束";
        pushLog(gSlots[i].name + " 定时充电结束");
      }
    }

    if (now - lastBtnPollMs >= 25) {
      lastBtnPollMs = now;
      pollSlotButtons(now);
    }

    if (now - lastLedBlinkMs >= 150) {
      lastLedBlinkMs = now;
      updateMcpLeds(now);
    }

    if (now - lastVoltCheckMs >= 500) {
      lastVoltCheckMs = now;
      readBusVolts();
      if (++inaTickDiv >= 2) { inaTickDiv = 0; sampleAllCurrents(); }
      if (busVolts > 2.0f && busVolts < BUS_VOLT_MIN) {
        int latest = -1;
        uint32_t latestT = 0;
        for (int i = 0; i < 6; i++) {
          if (gSlots[i].charging && gSlots[i].chargeStartMs >= latestT) {
            latestT = gSlots[i].chargeStartMs;
            latest = i;
          }
        }
        if (latest >= 0) {
          setCharge(latest, false);
          gSlots[latest].fault = true;
          gSlots[latest].lastEvent = "母线欠压卸载";
          pushLog("警告：5V 母线跌至 " + String(busVolts, 2) + "V，已关闭 " + gSlots[latest].name + " 充电");
        }
      }
    }
  }

  void pollSlotButtons(uint32_t now) {
    if (!mcpOk) return;
    uint8_t gpioa = mcpReadReg(0x12, 0xFF);
    for (int i = 0; i < 6; i++) {
      bool down = ((gpioa >> i) & 1) == 0;
      if (down != rawBtnDown[i]) {
        rawBtnDown[i] = down;
        btnChangeMs[i] = now;
      }
      if ((now - btnChangeMs[i]) >= 40 && down != stableBtnDown[i]) {
        stableBtnDown[i] = down;
        if (down) {
          if (gSlots[i].present) {
            slotBtnWakePending[i] = true;
            gSlots[i].waking = true;
            gSlots[i].fault = false;
            gSlots[i].lastEvent = "实体按键唤醒中...";
            updateLeds();
          } else {
            emptyFlashUntilMs[i] = now + 180;
            pushLog("实体按键：槽" + String(i + 1) + " 为空槽，跳过唤醒");
            updateMcpLeds(now);
          }
        }
      }
    }
  }

  // 更新前盖 6 颗 HL12C 3V 绿灯 (灭=搜不到/空槽, 0.3s闪烁=激活中, 常亮=Wi-Fi可搜到)
  void updateMcpLeds(uint32_t now) {
    if (!mcpOk) return;
    bool fastBlink = ((now / 300) % 2) == 0;
    bool faultBlink = ((now / 700) % 2) == 0;
    uint8_t mask = 0xFF; // 1=熄灭, 0=点亮 (低电平驱动 3V 绿灯)
    for (int i = 0; i < 6; i++) {
      const SlotState& s = gSlots[i];
      bool on = false;
      if (!s.present) {
        on = (emptyFlashUntilMs[i] > 0 && (int32_t)(emptyFlashUntilMs[i] - now) > 0);
      } else if (s.pressing || s.waking) {
        on = fastBlink;
      } else if (s.wifiOnline) {
        on = true;
      } else if (s.fault) {
        on = faultBlink;
      }
      if (on) mask &= ~(1u << i);
    }
    setMcpLedMask(mask);
  }

  void updateLeds() {
    for (int i = 0; i < 6; i++) {
      const SlotState& s = gSlots[i];
      if (!s.present)       leds[i] = CRGB::Black;
      else if (s.fault)     leds[i] = CRGB(220, 40, 40);   // 红：故障/未起充
      else if (s.pressing || s.waking) leds[i] = CRGB(40, 120, 255); // 蓝：激活唤醒中
      else if (s.wifiOnline) leds[i] = CRGB(35, 200, 100); // 绿：Wi-Fi 在线
      else if (s.charging)  leds[i] = CRGB(235, 145, 30);  // 橙：离线充电中
      else                  leds[i] = CRGB(30, 90, 120);   // 青暗：在位休眠/关机
    }
    FastLED.show();
    updateMcpLeds(millis());
  }

private:
  bool rawPresent[6] = {false};
  uint32_t lastDebounceMs[6] = {0};
  bool rawBtnDown[6] = {false};
  bool stableBtnDown[6] = {false};
  uint32_t btnChangeMs[6] = {0};
  uint32_t emptyFlashUntilMs[6] = {0};
  uint32_t lastBtnPollMs = 0;
  uint32_t lastLedBlinkMs = 0;
  uint8_t  lastMcpLedMask = 0xFF;
  uint32_t lastVoltCheckMs = 0;
  uint8_t  inaTickDiv = 0;
};
