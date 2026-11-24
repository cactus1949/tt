#pragma once
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <WiFi.h>
#include "config.h"
#include "hardware.h"
#include "smart_wake.h"

class OledUi {
public:
  Adafruit_SSD1306 display = Adafruit_SSD1306(128, 64, &Wire, -1);
  bool ok = false;
  uint8_t page = 0;
  uint32_t lastDrawMs = 0;
  uint32_t btnDownMs = 0;
  bool btnLongHandled = false;

  void begin() {
    ok = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
    if (!ok) {
      pushLog("未检测到 0.96 寸 OLED (0x3C)");
      return;
    }
    // 顶面内嵌如显示方向颠倒，改为 display.setRotation(2) 即可 180° 翻转
    display.setRotation(0);
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(16, 20);
    display.printf("WifiRack v%s", FW_VERSION);
    display.setCursor(14, 36);
    display.println("6-Slot Workstation");
    display.display();
  }

  void tick(HardwareCtrl& hw, SmartWakeEngine& wake) {
    // 实体按键：短按切页 (3 页循环)，长按 2 秒触发全槽一键智能开机
    bool pressed = (digitalRead(PIN_UI_BTN) == LOW);
    if (pressed) {
      if (btnDownMs == 0) {
        btnDownMs = millis();
        btnLongHandled = false;
      } else if (!btnLongHandled && (millis() - btnDownMs >= 2000)) {
        btnLongHandled = true;
        wake.queuedWakeAll = true;
      }
    } else if (btnDownMs > 0) {
      if (!btnLongHandled && (millis() - btnDownMs >= 50)) {
        page = (page + 1) % 3;
        draw(hw, wake);
      }
      btnDownMs = 0;
    }

    if (ok && (millis() - lastDrawMs >= 500)) {
      lastDrawMs = millis();
      draw(hw, wake);
    }
  }

  void draw(HardwareCtrl& hw, SmartWakeEngine& wake) {
    if (!ok) return;
    display.clearDisplay();
    if (page == 0) {
      // 第 1 页：大号实时时钟 + 下次计划 + 母线电压 + 6 槽可视化状态栏
      display.setTextSize(2);
      display.setCursor(0, 0);
      display.print(wake.nowString().substring(0, 5));
      display.setTextSize(1);
      display.setCursor(66, 0);
      display.printf("%.2fV", hw.busVolts);
      display.setCursor(66, 10);
      display.print("N:" + wake.nextScheduleHint());

      display.drawFastHLine(0, 22, 128, SSD1306_WHITE);

      for (int i = 0; i < 6; i++) {
        int x = 4 + i * 20;
        display.drawRect(x, 28, 17, 24, SSD1306_WHITE);
        if (gSlots[i].wifiOnline) {
          display.fillRect(x + 2, 30, 13, 10, SSD1306_WHITE);
        } else if (gSlots[i].present) {
          display.drawRect(x + 3, 31, 11, 8, SSD1306_WHITE);
        }
        display.setCursor(x + 6, 42);
        display.print(i + 1);
        if (gSlots[i].charging) {
          display.setCursor(x + 6, 55);
          display.print("+");
        } else if (gSlots[i].fault) {
          display.setCursor(x + 6, 55);
          display.print("!");
        }
      }
    } else if (page == 1) {
      // 第 2 页：6 槽实时充电电流 (INA3221) 与 HiLink 电量
      display.setTextSize(1);
      display.setCursor(0, 0);
      display.printf("CHG %.2fA  %.2fV", hw.totalChargeMa() / 1000.0f, hw.busVolts);
      display.drawFastHLine(0, 10, 128, SSD1306_WHITE);
      for (int i = 0; i < 6; i++) {
        int col = (i % 2) * 64;
        int row = 15 + (i / 2) * 16;
        display.setCursor(col, row);
        if (!gSlots[i].present) {
          display.printf("%d:--", i + 1);
        } else if (gSlots[i].charging) {
          display.printf("%d:%4.0fmA", i + 1, gSlots[i].chargeMa);
        } else if (gSlots[i].batteryPct >= 0) {
          display.printf("%d:%3d%%", i + 1, gSlots[i].batteryPct);
        } else {
          display.printf("%d:%s", i + 1, gSlots[i].wifiOnline ? "ON" : "IDLE");
        }
      }
    } else {
      // 第 3 页：网络与 I2C 硬件状态
      display.setTextSize(1);
      display.setCursor(0, 0);
      display.printf("WifiRack v%s NET", FW_VERSION);
      display.drawFastHLine(0, 10, 128, SSD1306_WHITE);
      display.setCursor(0, 14);
      if (WiFi.status() == WL_CONNECTED) {
        display.println("STA: " + WiFi.SSID().substring(0, 14));
        display.println("IP:  " + WiFi.localIP().toString());
      } else {
        display.println("AP: WifiRack-Setup");
        display.println("IP: 192.168.4.1");
      }
      display.println("URL: wifirack.local");
      display.printf("CHG:%d/%d RTC:%s\n", hw.activeChargeCount(), gCfg.maxConcurrentCharge, wake.rtcOk ? "OK" : "NO");
      display.printf("INA1:%s  INA2:%s", hw.inaOk[0] ? "OK" : "NO", hw.inaOk[1] ? "OK" : "NO");
    }
    display.display();
  }
};
