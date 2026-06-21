/*
  智能物流閃電麥香 — Arduino Uno 驅動端 V7.8
  OLED方向燈 + BUZZER完整修正版 + 前進左右輪校正

  這份燒到 Arduino Uno。

  功能：
  1. 接收 ESP32 控制指令
  2. 馬達控制
  3. 超音波防撞、限速、避障、停車輔助
  4. 循跡模式
  5. 回傳距離 / 模式 / 循跡 / 警示到 ESP32
  6. OLED 只做方向燈顯示
  7. BUZZER 補回：
     - 倒車提示
     - 靠近障礙物提示
     - 危險距離快速警報
     - 模式切換短提示音
     - 停車完成長提示音
     - 循跡丟線提示，可開關
  8. 只有前進時做左右輪速度校正

  接線：
  左馬達：D9 / D10
  右馬達：D5 / D6
  超音波：Trig D7 / Echo D8
  蜂鳴器：D4
  循跡：A0 / A1
  OLED：Sensor Shield IIC，Uno I2C = A4/A5

  ESP32 通訊：
  ESP32 GPIO17 TX -> Uno D11 RX
  Uno D12 TX -> 分壓後 -> ESP32 GPIO16 RX
  ESP32 GND -> Uno / Shield GND
*/

#include <SoftwareSerial.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define DEBUG_USB 0

// ===== 馬達腳位 =====
const byte LEFT_MOTOR_A_PIN  = 9;
const byte LEFT_MOTOR_B_PIN  = 10;
const byte RIGHT_MOTOR_A_PIN = 5;
const byte RIGHT_MOTOR_B_PIN = 6;

// ===== 超音波腳位 =====
const byte ULTRASONIC_TRIG_PIN = 7;
const byte ULTRASONIC_ECHO_PIN = 8;

// ===== 蜂鳴器腳位 =====
const byte BUZZER_PIN = 4;

// 有源蜂鳴器 true；無源蜂鳴器 false
const bool ACTIVE_BUZZER = false;

// 是否啟用模式提示、循跡丟線提示
const bool ENABLE_MODE_BEEP = true;
const bool ENABLE_LINE_LOST_BEEP = true;

// ===== 循跡腳位 =====
const byte LINE_LEFT_PIN  = A0;
const byte LINE_RIGHT_PIN = A1;

// ===== ESP32 通訊 =====
const byte ESP_RX_PIN = 11;
const byte ESP_TX_PIN = 12;
const unsigned long ESP_BAUD = 38400;

// ===== OLED =====
#define USE_OLED 1
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define OLED_RESET -1
#define OLED_ADDR 0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
bool oledReady = false;
String oledState = "";

// ===== 馬達方向校正 =====
const bool INVERT_LEFT  = false;
const bool INVERT_RIGHT = true;

// ===== 前進專用左右輪速度校正 =====
// 車子前進往左偏：降低右輪，例如 RIGHT = 0.88
// 車子前進往右偏：降低左輪，例如 LEFT = 0.88
const float FORWARD_LEFT_TRIM  = 1.00;
const float FORWARD_RIGHT_TRIM = 0.88;

// ===== 速度設定 =====
const byte MANUAL_SPEED    = 205;
const byte TURN_SPEED      = 165;
const byte LINE_SPEED      = 105;
const byte LINE_TURN_SPEED = 90;
const byte AVOID_SPEED     = 145;
const byte PARK_SPEED      = 95;

// ===== 距離設定 =====
const int STOP_DIST_CM   = 15;
const int SLOW_DIST_CM   = 35;
const int PARK_TARGET_CM = 12;

// 多數循跡模組黑線為 LOW；如果相反，改 HIGH
const byte LINE_DETECTED_LEVEL = LOW;

const byte LINE_SAMPLE_COUNT = 7;
const byte LINE_REQUIRED_HITS = 5;

// ===== 時間設定 =====
const unsigned long LINK_TIMEOUT_MS = 2300;
const unsigned long TELEMETRY_MS    = 220;
const unsigned long DIST_CACHE_MS   = 90;

// ===== 模式 =====
enum DriveMode {
  MODE_MANUAL = 0,
  MODE_LINE   = 1,
  MODE_AVOID  = 2,
  MODE_PARK   = 3
};

DriveMode activeMode = MODE_MANUAL;
SoftwareSerial espLink(ESP_RX_PIN, ESP_TX_PIN);

char rxLine[48];
byte rxLen = 0;

unsigned long lastByteMs = 0;
unsigned long lastTelemetryMs = 0;
unsigned long lastDistanceMs = 0;

long cachedDist = -1;
byte alertLevel = 0;

// ===== 蜂鳴器 =====
enum BeepMode {
  BEEP_NONE = 0,
  BEEP_REVERSE,
  BEEP_SLOW,
  BEEP_DANGER,
  BEEP_LINE_LOST
};

BeepMode beepMode = BEEP_NONE;
bool buzzerState = false;
unsigned long lastBeepToggleMs = 0;

unsigned long oneShotUntilMs = 0;
byte modeBeepRemain = 0;
unsigned long nextModeBeepMs = 0;

// ===== 避障狀態機 =====
enum AvoidStep {
  AVOID_FORWARD = 0,
  AVOID_STOP,
  AVOID_BACK,
  AVOID_TURN
};

AvoidStep avoidStep = AVOID_FORWARD;
unsigned long avoidStepStartMs = 0;

// ===== 停車輔助 =====
bool parkDone = false;

// ===== 小工具 =====
char toUpperCommand(char c) {
  if (c >= 'a' && c <= 'z') return c - 32;
  return c;
}

// ===== OLED 方向燈 =====
void drawDirectionOLED(const String &state, const String &mainText) {
#if USE_OLED
  if (!oledReady) return;
  if (oledState == state) return;

  oledState = state;

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(3);

  int16_t x1, y1;
  uint16_t w, h;
  display.getTextBounds(mainText, 0, 0, &x1, &y1, &w, &h);

  int x = (SCREEN_WIDTH - w) / 2;
  int y = (SCREEN_HEIGHT - h) / 2;

  display.setCursor(x, y);
  display.println(mainText);
  display.display();
#endif
}

void showStop()  { drawDirectionOLED("STOP", "STOP"); }
void showGo()    { drawDirectionOLED("GO", "^"); }
void showBack()  { drawDirectionOLED("BACK", "v"); }
void showLeft()  { drawDirectionOLED("LEFT", "<<<"); }
void showRight() { drawDirectionOLED("RIGHT", ">>>"); }

// ===== 蜂鳴器 =====
void buzzerOn() {
  if (ACTIVE_BUZZER) {
    digitalWrite(BUZZER_PIN, HIGH);
  } else {
    tone(BUZZER_PIN, 2200);
  }
}

void buzzerOff() {
  if (ACTIVE_BUZZER) {
    digitalWrite(BUZZER_PIN, LOW);
  } else {
    noTone(BUZZER_PIN);
  }
}

void beepOnce(unsigned int ms) {
  buzzerOn();
  oneShotUntilMs = millis() + ms;
}

void setBeepMode(BeepMode mode) {
  beepMode = mode;
}

void stopBeep() {
  beepMode = BEEP_NONE;
  buzzerState = false;
  oneShotUntilMs = 0;
  modeBeepRemain = 0;
  buzzerOff();
}

void startModeBeep(byte count) {
  if (!ENABLE_MODE_BEEP) return;
  modeBeepRemain = count;
  nextModeBeepMs = 0;
}

void updateModeBeep() {
  if (modeBeepRemain == 0) return;
  if (oneShotUntilMs > 0) return;

  unsigned long now = millis();

  if (nextModeBeepMs == 0 || now >= nextModeBeepMs) {
    beepOnce(75);
    modeBeepRemain--;
    nextModeBeepMs = now + 160;
  }
}

void updateBuzzer() {
  unsigned long now = millis();

  if (oneShotUntilMs > 0) {
    if (now >= oneShotUntilMs) {
      oneShotUntilMs = 0;
      buzzerOff();
    } else {
      return;
    }
  }

  updateModeBeep();

  if (oneShotUntilMs > 0) return;

  unsigned int onTime = 0;
  unsigned int offTime = 0;

  switch (beepMode) {
    case BEEP_REVERSE:
      onTime = 100;
      offTime = 650;
      break;

    case BEEP_SLOW:
      onTime = 80;
      offTime = 420;
      break;

    case BEEP_DANGER:
      onTime = 90;
      offTime = 90;
      break;

    case BEEP_LINE_LOST:
      onTime = 70;
      offTime = 720;
      break;

    default:
      buzzerOff();
      buzzerState = false;
      return;
  }

  unsigned int interval = buzzerState ? onTime : offTime;

  if (now - lastBeepToggleMs >= interval) {
    lastBeepToggleMs = now;
    buzzerState = !buzzerState;

    if (buzzerState) buzzerOn();
    else buzzerOff();
  }
}

// ===== 馬達控制 =====
void writeMotor(byte pinA, byte pinB, int speed) {
  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    analogWrite(pinA, speed);
    analogWrite(pinB, 0);
  } else if (speed < 0) {
    analogWrite(pinA, 0);
    analogWrite(pinB, -speed);
  } else {
    analogWrite(pinA, 0);
    analogWrite(pinB, 0);
  }
}

void setLeftMotor(int speed) {
  if (INVERT_LEFT) speed = -speed;
  writeMotor(LEFT_MOTOR_A_PIN, LEFT_MOTOR_B_PIN, speed);
}

void setRightMotor(int speed) {
  if (INVERT_RIGHT) speed = -speed;
  writeMotor(RIGHT_MOTOR_A_PIN, RIGHT_MOTOR_B_PIN, speed);
}

void updateDirectionOLEDBySpeed(int leftSpeed, int rightSpeed) {
  if (leftSpeed == 0 && rightSpeed == 0) {
    showStop();
  } else if (leftSpeed > 30 && rightSpeed > 30) {
    showGo();
  } else if (leftSpeed < -30 && rightSpeed < -30) {
    showBack();
  } else if (leftSpeed < rightSpeed) {
    showLeft();
  } else if (leftSpeed > rightSpeed) {
    showRight();
  }
}

void setDriveRaw(int leftSpeed, int rightSpeed) {
  if (leftSpeed > 0 && rightSpeed > 0) {
    leftSpeed  = (int)(leftSpeed * FORWARD_LEFT_TRIM);
    rightSpeed = (int)(rightSpeed * FORWARD_RIGHT_TRIM);
  }

  leftSpeed  = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  setLeftMotor(leftSpeed);
  setRightMotor(rightSpeed);
  updateDirectionOLEDBySpeed(leftSpeed, rightSpeed);
}

void stopMotors() {
  setDriveRaw(0, 0);
}

// ===== 超音波 =====
long readDistanceCM() {
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ULTRASONIC_ECHO_PIN, HIGH, 18000UL);

  if (duration == 0) return -1;

  long cm = duration / 58;

  if (cm < 2 || cm > 350) return -1;

  return cm;
}

long getDistanceCached() {
  unsigned long now = millis();

  if (now - lastDistanceMs >= DIST_CACHE_MS) {
    lastDistanceMs = now;
    cachedDist = readDistanceCM();

    if (cachedDist > 0 && cachedDist <= STOP_DIST_CM) {
      alertLevel = 2;
    } else if (cachedDist > 0 && cachedDist <= SLOW_DIST_CM) {
      alertLevel = 1;
    } else {
      alertLevel = 0;
    }
  }

  return cachedDist;
}

// ===== 安全行駛 =====
void setDriveSafe(int leftSpeed, int rightSpeed) {
  long d = getDistanceCached();

  bool forwardIntent = (leftSpeed > 30 && rightSpeed > 30);
  bool reverseIntent = (leftSpeed < -30 && rightSpeed < -30);

  if (forwardIntent && d > 0 && d <= STOP_DIST_CM) {
    stopMotors();
    setBeepMode(BEEP_DANGER);
    return;
  }

  if (forwardIntent && d > 0 && d <= SLOW_DIST_CM) {
    leftSpeed = constrain(leftSpeed, -255, 105);
    rightSpeed = constrain(rightSpeed, -255, 105);
    setBeepMode(BEEP_SLOW);
  } else if (reverseIntent) {
    setBeepMode(BEEP_REVERSE);
  } else {
    if (beepMode == BEEP_DANGER || beepMode == BEEP_SLOW || beepMode == BEEP_REVERSE) {
      setBeepMode(BEEP_NONE);
    }
  }

  setDriveRaw(leftSpeed, rightSpeed);
}

void driveForward(byte speed) {
  setDriveSafe(speed, speed);
}

void driveBackward(byte speed) {
  setDriveSafe(-speed, -speed);
}

void turnLeft(byte speed) {
  setDriveSafe(-speed, speed);
}

void turnRight(byte speed) {
  setDriveSafe(speed, -speed);
}

// ===== 循跡 =====
bool lineDetected(byte pin) {
  byte hits = 0;

  for (byte i = 0; i < LINE_SAMPLE_COUNT; i++) {
    if (digitalRead(pin) == LINE_DETECTED_LEVEL) hits++;
    delayMicroseconds(350);
  }

  return hits >= LINE_REQUIRED_HITS;
}

void runLineMode() {
  bool left = lineDetected(LINE_LEFT_PIN);
  bool right = lineDetected(LINE_RIGHT_PIN);

  long d = getDistanceCached();

  if (d > 0 && d <= STOP_DIST_CM) {
    stopMotors();
    setBeepMode(BEEP_DANGER);
    return;
  }

  if (left && right) {
    if (beepMode == BEEP_LINE_LOST) setBeepMode(BEEP_NONE);
    setDriveSafe(LINE_SPEED, LINE_SPEED);
  } else if (left && !right) {
    if (beepMode == BEEP_LINE_LOST) setBeepMode(BEEP_NONE);
    setDriveSafe(-LINE_TURN_SPEED, LINE_TURN_SPEED);
  } else if (!left && right) {
    if (beepMode == BEEP_LINE_LOST) setBeepMode(BEEP_NONE);
    setDriveSafe(LINE_TURN_SPEED, -LINE_TURN_SPEED);
  } else {
    stopMotors();
    if (ENABLE_LINE_LOST_BEEP) setBeepMode(BEEP_LINE_LOST);
  }
}

// ===== 避障狀態機 =====
void resetAvoidState() {
  avoidStep = AVOID_FORWARD;
  avoidStepStartMs = millis();
}

void runAvoidMode() {
  long d = getDistanceCached();
  unsigned long now = millis();

  if (d < 0) {
    stopMotors();
    setBeepMode(BEEP_NONE);
    return;
  }

  switch (avoidStep) {
    case AVOID_FORWARD:
      if (d <= STOP_DIST_CM) {
        stopMotors();
        setBeepMode(BEEP_DANGER);
        avoidStep = AVOID_STOP;
        avoidStepStartMs = now;
      } else if (d <= SLOW_DIST_CM) {
        setBeepMode(BEEP_SLOW);
        setDriveRaw(90, 90);
      } else {
        setBeepMode(BEEP_NONE);
        setDriveRaw(AVOID_SPEED, AVOID_SPEED);
      }
      break;

    case AVOID_STOP:
      stopMotors();
      if (now - avoidStepStartMs >= 100) {
        avoidStep = AVOID_BACK;
        avoidStepStartMs = now;
      }
      break;

    case AVOID_BACK:
      setBeepMode(BEEP_REVERSE);
      setDriveRaw(-130, -130);
      if (now - avoidStepStartMs >= 280) {
        avoidStep = AVOID_TURN;
        avoidStepStartMs = now;
      }
      break;

    case AVOID_TURN:
      setDriveRaw(-150, 150);
      if (now - avoidStepStartMs >= 360) {
        avoidStep = AVOID_FORWARD;
        avoidStepStartMs = now;
      }
      break;
  }
}

// ===== 停車輔助 =====
void runParkMode() {
  long d = getDistanceCached();

  if (d < 0) {
    stopMotors();
    setBeepMode(BEEP_NONE);
    return;
  }

  if (d > PARK_TARGET_CM + 6) {
    parkDone = false;
    setDriveRaw(PARK_SPEED, PARK_SPEED);
    setBeepMode(BEEP_SLOW);
  } else if (d < PARK_TARGET_CM - 3) {
    parkDone = false;
    setDriveRaw(-PARK_SPEED, -PARK_SPEED);
    setBeepMode(BEEP_REVERSE);
  } else {
    stopMotors();
    setBeepMode(BEEP_NONE);

    if (!parkDone) {
      beepOnce(500);
      parkDone = true;
    }
  }
}

// ===== 指令檢查碼 =====
bool checkAndStripChecksum(char *line) {
  char *star = strrchr(line, '*');

  if (star == NULL) return true;

  if (star[1] == '\0' || star[2] == '\0' || star[3] != '\0') return false;

  char *endp;
  long given = strtol(star + 1, &endp, 16);

  if (endp != star + 3) return false;

  *star = '\0';

  byte calc = 0;

  for (char *p = line; *p; p++) {
    calc ^= (byte)(*p);
  }

  return calc == (byte)given;
}

void handleDriveCommand(char *body) {
  char *comma = strchr(body, ',');

  if (comma == NULL) return;

  *comma = '\0';

  int left = constrain(atoi(body), -255, 255);
  int right = constrain(atoi(comma + 1), -255, 255);

  if (activeMode == MODE_MANUAL) {
    setDriveSafe(left, right);
  }
}

void changeMode(DriveMode newMode) {
  activeMode = newMode;
  stopMotors();
  setBeepMode(BEEP_NONE);
  parkDone = false;
  resetAvoidState();
}

void handleSingleCommand(char raw) {
  char cmd = toUpperCommand(raw);

  if (cmd == 'H') return;

  switch (cmd) {
    case 'M':
      changeMode(MODE_MANUAL);
      startModeBeep(1);
      break;

    case 'T':
      changeMode(MODE_LINE);
      startModeBeep(2);
      break;

    case 'O':
    case 'A':
      changeMode(MODE_AVOID);
      startModeBeep(3);
      break;

    case 'P':
      changeMode(MODE_PARK);
      startModeBeep(4);
      break;

    case 'S':
      changeMode(MODE_MANUAL);
      break;

    case 'F':
      changeMode(MODE_MANUAL);
      driveForward(MANUAL_SPEED);
      break;

    case 'B':
      changeMode(MODE_MANUAL);
      driveBackward(MANUAL_SPEED);
      break;

    case 'L':
      changeMode(MODE_MANUAL);
      turnLeft(TURN_SPEED);
      break;

    case 'R':
      changeMode(MODE_MANUAL);
      turnRight(TURN_SPEED);
      break;
  }
}

void handleCommandLine(char *line) {
  if (line[0] == '\0') return;

  if (!checkAndStripChecksum(line)) return;

  if (line[0] == '=') {
    handleDriveCommand(line + 1);
  } else {
    handleSingleCommand(line[0]);
  }
}

void readEspCommands() {
  while (espLink.available() > 0) {
    char c = espLink.read();
    lastByteMs = millis();

    if (c == '\n' || c == '\r') {
      rxLine[rxLen] = '\0';
      handleCommandLine(rxLine);
      rxLen = 0;
    } else if (rxLen < sizeof(rxLine) - 1) {
      rxLine[rxLen++] = c;
    } else {
      rxLen = 0;
    }
  }
}

void sendTelemetry() {
  unsigned long now = millis();

  if (now - lastTelemetryMs < TELEMETRY_MS) return;

  lastTelemetryMs = now;

  long d = getDistanceCached();

  int l = lineDetected(LINE_LEFT_PIN) ? 1 : 0;
  int r = lineDetected(LINE_RIGHT_PIN) ? 1 : 0;

  espLink.print('#');
  espLink.print((int)activeMode);
  espLink.print(',');
  espLink.print(d);
  espLink.print(',');
  espLink.print(l);
  espLink.print(',');
  espLink.print(r);
  espLink.print(',');
  espLink.print(alertLevel);
  espLink.print('\n');
}

void applyFailsafe() {
  if (lastByteMs == 0) return;

  if (millis() - lastByteMs > LINK_TIMEOUT_MS) {
    activeMode = MODE_MANUAL;
    stopMotors();
    setBeepMode(BEEP_NONE);
    showStop();
  }
}

void setup() {
  pinMode(LEFT_MOTOR_A_PIN, OUTPUT);
  pinMode(LEFT_MOTOR_B_PIN, OUTPUT);
  pinMode(RIGHT_MOTOR_A_PIN, OUTPUT);
  pinMode(RIGHT_MOTOR_B_PIN, OUTPUT);

  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);

  pinMode(BUZZER_PIN, OUTPUT);
  buzzerOff();

  pinMode(LINE_LEFT_PIN, INPUT);
  pinMode(LINE_RIGHT_PIN, INPUT);

  stopMotors();

#if DEBUG_USB
  Serial.begin(115200);
#endif

#if USE_OLED
  Wire.begin();
  oledReady = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);

  if (oledReady) {
    display.clearDisplay();
    display.display();
    showStop();
  }
#endif

  espLink.begin(ESP_BAUD);

  resetAvoidState();
  beepOnce(120);
}

void loop() {
  readEspCommands();
  applyFailsafe();

  if (activeMode == MODE_LINE) {
    runLineMode();
  } else if (activeMode == MODE_AVOID) {
    runAvoidMode();
  } else if (activeMode == MODE_PARK) {
    runParkMode();
  }

  sendTelemetry();
  updateBuzzer();

  delay(1);
}
