#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// WifiRack 单舵机标定与按键测试程序 (ESP32 + PCA9685 + MG90S)
// 接线: ESP32 3V3->VCC, GND->GND, D21->SDA, D22->SCL, D5->OE; 明纬5V->绿端子V+/GND; MG90S->CH0
constexpr int sdaPin = 21;
constexpr int sclPin = 22;
constexpr int outputEnablePin = 5;
constexpr uint8_t servoChannel = 0;

// 安全脉宽边界 (MG90S 50Hz: 500us≈0°, 1500us≈90°, 2500us≈180°)
constexpr uint16_t minSafeUs = 600;
constexpr uint16_t maxSafeUs = 2400;
constexpr uint16_t centerUs  = 1500;
constexpr uint16_t testUs    = 1650;

// 与正式固件 firmware/src/config.h 一致的长短按时长
constexpr uint32_t shortPressMs = 550;
constexpr uint32_t longPressMs  = 3200;

// 微调步进与平滑速度
constexpr int smallStepUs   = 20;   // ≈ 1.8° (精调按键触发点)
constexpr int mediumStepUs  = 60;   // ≈ 5.4° (空槽快速找行程)
constexpr int smoothStepUs  = 10;   // 平滑移动单步
constexpr int smoothDelayMs = 12;   // 平滑移动间隔

Adafruit_PWMServoDriver driver(0x40);

bool hasKnownPos  = false;
bool outputActive = false;
bool holdTorque   = false;          // 默认动作完毕自动松力，防堵转发热
uint16_t currentUs = centerUs;

bool restSet  = false;
bool pressSet = false;
uint16_t restUs  = centerUs;
uint16_t pressUs = centerUs;

String inputBuf;
uint32_t lastCharMs = 0;

int usToDeg(uint16_t us) {
  long deg = ((long)us - 500L) * 180L / 2000L;
  return (int)constrain(deg, 0L, 180L);
}

void disableOutput() {
  driver.setPWM(servoChannel, 0, 0);
  digitalWrite(outputEnablePin, HIGH);
  outputActive = false;
}

void enableOutputAt(uint16_t us) {
  driver.writeMicroseconds(servoChannel, us);
  if (!outputActive) {
    digitalWrite(outputEnablePin, LOW);
    outputActive = true;
  }
}

void moveSmooth(uint16_t targetUs) {
  targetUs = constrain(targetUs, minSafeUs, maxSafeUs);
  if (!hasKnownPos) {
    enableOutputAt(targetUs);
    delay(600);
    currentUs = targetUs;
    hasKnownPos = true;
    return;
  }

  enableOutputAt(currentUs);
  if (targetUs == currentUs) {
    delay(120);
    return;
  }

  int dir = (targetUs > currentUs) ? 1 : -1;
  int pos = (int)currentUs;
  while (pos != (int)targetUs) {
    pos += dir * smoothStepUs;
    if ((dir > 0 && pos > (int)targetUs) || (dir < 0 && pos < (int)targetUs)) {
      pos = (int)targetUs;
    }
    driver.writeMicroseconds(servoChannel, (uint16_t)pos);
    delay(smoothDelayMs);
  }
  currentUs = targetUs;
}

// 移动到指定位置；默认停稳后自动松力 (发 h 可切换保持力矩)
void jogTo(uint16_t targetUs, const char* label = nullptr) {
  targetUs = constrain(targetUs, minSafeUs, maxSafeUs);
  moveSmooth(targetUs);
  delay(holdTorque ? 120 : 450);
  if (!holdTorque) {
    disableOutput();
  }
  if (label) {
    Serial.print(label);
    Serial.print(" -> ");
  }
  Serial.print(currentUs);
  Serial.print(" us (≈ ");
  Serial.print(usToDeg(currentUs));
  Serial.print("°)");
  Serial.println(holdTorque ? " [保持力矩]" : " [已自动松力]");
}

// 按住期间轮询串口，随时发 x 可急停退回
bool holdWithAbort(uint32_t durationMs) {
  uint32_t start = millis();
  while (millis() - start < durationMs) {
    while (Serial.available()) {
      char ch = (char)Serial.read();
      if (ch == 'x' || ch == 'X') {
        return true;  // 触发急停
      }
    }
    delay(20);
  }
  return false;
}

void runPressAction(bool isLong) {
  if (!restSet || !pressSet) {
    Serial.println("请先标定两个位置: 移到退回位发 sr，移到按下位发 sp，再发 p 或 l。");
    return;
  }
  if (restUs == pressUs) {
    Serial.println("待机位(rest)和按下位(press)相同，请重新用 sr / sp 分别标定。");
    return;
  }

  uint32_t holdMs = isLong ? longPressMs : shortPressMs;
  Serial.print(isLong ? "执行长按 (" : "执行短按 (");
  Serial.print(holdMs);
  Serial.print("ms): ");
  Serial.print(restUs);
  Serial.print(" -> ");
  Serial.print(pressUs);
  Serial.println(" us (过程中随时发 x 急停退回)...");

  moveSmooth(restUs);
  delay(120);
  moveSmooth(pressUs);

  bool aborted = holdWithAbort(holdMs);
  moveSmooth(restUs);
  delay(180);
  disableOutput();

  if (aborted) {
    Serial.println("已急停并退回待机位、关闭输出。");
  } else {
    Serial.println("按压完成，已退回待机位并松力。");
  }
}

void runQuickTest() {
  Serial.println("基础空载测试: 1500 -> 1650 -> 1500 us...");
  moveSmooth(centerUs);
  delay(500);
  moveSmooth(testUs);
  delay(600);
  moveSmooth(centerUs);
  delay(500);
  disableOutput();
  Serial.println("完成并已松力。可继续发 c / + / - / 数值 进行标定。");
}

void printStatus() {
  Serial.println("----- 当前状态 -----");
  Serial.print("当前位置 : ");
  Serial.print(currentUs);
  Serial.print(" us (≈ ");
  Serial.print(usToDeg(currentUs));
  Serial.println("°)");

  Serial.print("待机位(rest) : ");
  if (restSet) {
    Serial.print(restUs);
    Serial.print(" us -> 正式固件 restDeg = ");
    Serial.println(usToDeg(restUs));
  } else {
    Serial.println("未设置 (移到位后发 sr)");
  }

  Serial.print("按下位(press): ");
  if (pressSet) {
    Serial.print(pressUs);
    Serial.print(" us -> 正式固件 pressDeg = ");
    Serial.println(usToDeg(pressUs));
  } else {
    Serial.println("未设置 (移到位后发 sp)");
  }

  Serial.print("点动后松力   : ");
  Serial.println(holdTorque ? "否 (保持力矩，小心堵转)" : "是 (自动松力，推荐)");
  Serial.println("--------------------");
}

void printHelp() {
  Serial.println();
  Serial.println("=== MG90S 单槽按键标定工具 (115200) ===");
  Serial.println("  c         : 归中到 1500us (90°)，装摇臂前先执行");
  Serial.println("  t         : 基础空载小幅测试 (1500->1650->1500)");
  Serial.println("  + / -     : 小步微调 ±20us (≈1.8°)");
  Serial.println("  ] / [     : 中步调整 ±60us (≈5.4°)，也可用 ++ / --");
  Serial.println("  600..2400 : 直接输入脉宽数值，如 1350 或 1720");
  Serial.println("  sr        : 将当前位置存为【待机/退回位 rest】");
  Serial.println("  sp        : 将当前位置存为【按下位 press】");
  Serial.println("  r         : 回到已保存的待机位 rest");
  Serial.println("  p         : 测试短按 (550ms 后自动退回并松力)");
  Serial.println("  l         : 测试长按开机 (3200ms 后自动退回并松力)");
  Serial.println("  h         : 切换点动后是否保持力矩 (默认自动松力)");
  Serial.println("  x         : 急停 / 立刻松力关闭输出");
  Serial.println("  s / ?     : 查看已标定角度 / 显示本帮助");
  Serial.println("=======================================");
}

bool isAllDigits(const String& s) {
  if (s.length() == 0) return false;
  for (size_t i = 0; i < s.length(); i++) {
    if (!isDigit((unsigned char)s[i])) return false;
  }
  return true;
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  String low = cmd;
  low.toLowerCase();

  if (low == "x") {
    disableOutput();
    Serial.println("已关闭 PWM 输出 (松力)。");
  } else if (low == "?") {
    printHelp();
  } else if (low == "s") {
    printStatus();
  } else if (low == "c") {
    jogTo(centerUs, "归中位");
  } else if (low == "t") {
    runQuickTest();
  } else if (low == "+") {
    jogTo((uint16_t)constrain((int)currentUs + smallStepUs, (int)minSafeUs, (int)maxSafeUs), "微调 +20us");
  } else if (low == "-") {
    jogTo((uint16_t)constrain((int)currentUs - smallStepUs, (int)minSafeUs, (int)maxSafeUs), "微调 -20us");
  } else if (low == "]" || low == "++") {
    jogTo((uint16_t)constrain((int)currentUs + mediumStepUs, (int)minSafeUs, (int)maxSafeUs), "中步 +60us");
  } else if (low == "[" || low == "--") {
    jogTo((uint16_t)constrain((int)currentUs - mediumStepUs, (int)minSafeUs, (int)maxSafeUs), "中步 -60us");
  } else if (low == "sr") {
    restUs = currentUs;
    restSet = true;
    Serial.print("已保存待机位 rest = ");
    Serial.print(restUs);
    Serial.print(" us (restDeg = ");
    Serial.print(usToDeg(restUs));
    Serial.println("°)");
  } else if (low == "sp") {
    pressUs = currentUs;
    pressSet = true;
    Serial.print("已保存按下位 press = ");
    Serial.print(pressUs);
    Serial.print(" us (pressDeg = ");
    Serial.print(usToDeg(pressUs));
    Serial.println("°)");
  } else if (low == "r") {
    if (!restSet) {
      Serial.println("尚未设置待机位，请先移到退回位发 sr。");
    } else {
      jogTo(restUs, "回待机位");
    }
  } else if (low == "p") {
    runPressAction(false);
  } else if (low == "l") {
    runPressAction(true);
  } else if (low == "h") {
    holdTorque = !holdTorque;
    if (!holdTorque) disableOutput();
    Serial.println(holdTorque ? "已切换为【点动后保持力矩】(用完请发 x 松力)" : "已切换为【点动后自动松力】(已松力)");
  } else if (isAllDigits(low)) {
    long val = low.toInt();
    if (val < minSafeUs || val > maxSafeUs) {
      Serial.print("数值超出安全范围 (");
      Serial.print(minSafeUs);
      Serial.print("..");
      Serial.print(maxSafeUs);
      Serial.println(" us)，已拒绝。");
    } else {
      jogTo((uint16_t)val, "定位");
    }
  } else {
    Serial.print("未知指令: ");
    Serial.print(cmd);
    Serial.println(" (发 ? 查看全部指令)");
  }
}

void setup() {
  Serial.begin(115200);
  // 优先拉高 OE，防止上电瞬间舵机抖动
  pinMode(outputEnablePin, OUTPUT);
  digitalWrite(outputEnablePin, HIGH);

  Wire.begin(sdaPin, sclPin);
  Wire.beginTransmission(0x40);
  if (Wire.endTransmission() != 0 || !driver.begin()) {
    Serial.println("未检测到 PCA9685 (0x40)！请检查 3V3->VCC、GND->GND、D21->SDA、D22->SCL。");
    while (true) delay(500);
  }
  driver.setOscillatorFrequency(27000000);
  driver.setPWMFreq(50);
  driver.setPWM(servoChannel, 0, 0);

  delay(200);
  printHelp();
  Serial.println("就绪 (输出已禁用)。首次请先不装摇臂，发 c 归中或发 t 空载测试。");
}

void loop() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r' || ch == '\n') {
      if (inputBuf.length() > 0) {
        String cmd = inputBuf;
        inputBuf = "";
        handleCommand(cmd);
      }
    } else if (inputBuf.length() < 32) {
      inputBuf += ch;
      lastCharMs = millis();
    }
  }

  // 兼容串口监视器选了"无换行符"的情况：收到字符静默 150ms 后自动执行
  if (inputBuf.length() > 0 && (millis() - lastCharMs) >= 150) {
    String cmd = inputBuf;
    inputBuf = "";
    handleCommand(cmd);
  }

  delay(10);
}
