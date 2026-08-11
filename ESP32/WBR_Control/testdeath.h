#ifndef WHEEL_DEADZONE_TEST_H
#define WHEEL_DEADZONE_TEST_H

#include <Arduino.h>
#include "Params.h"
#include "MGServo.h"

namespace WheelDeadzoneTest {

#define TEST_SERIAL Serial0

// 与运行代码一致：左轮 UART1/ID1，右轮 UART2/ID2。
HardwareSerial leftSerial(1);
HardwareSerial rightSerial(2);
MGServo leftMotor(1, leftSerial, true);
MGServo rightMotor(2, rightSerial, true);

constexpr int16_t MAX_COMMAND = 100;
constexpr int16_t DEFAULT_STEP = 1;
constexpr uint32_t STEP_DURATION_MS = 700;
constexpr uint32_t SAMPLE_INTERVAL_MS = 100;
constexpr float MOVING_THRESHOLD_DEG_S = 5.0f;
constexpr uint8_t REQUIRED_MOVING_SAMPLES = 3;
constexpr uint32_t MANUAL_WATCHDOG_MS = 1000;

struct ScanState {
  bool active = false;
  MGServo* motor = nullptr;
  const char* name = "";
  int8_t direction = 1;
  int16_t command = 0;
  int16_t step = DEFAULT_STEP;
  uint8_t movingSamples = 0;
  uint32_t stepStartMs = 0;
  uint32_t lastSampleMs = 0;
};

ScanState scan;
String commandLine;
bool manualActive = false;
uint32_t lastManualCommandMs = 0;

void stopAll() {
  leftMotor.sendTorqueControlCommand(0);
  rightMotor.sendTorqueControlCommand(0);
  scan.active = false;
  manualActive = false;
}

MGServo* getMotor(const char* token, const char** name) {
  if (!strcmp(token, "lw") || !strcmp(token, "LW")) {
    *name = "lw";
    return &leftMotor;
  }
  if (!strcmp(token, "rw") || !strcmp(token, "RW")) {
    *name = "rw";
    return &rightMotor;
  }
  return nullptr;
}

void printHelp() {
  TEST_SERIAL.println("\n=== Wheel dead-zone test ===");
  TEST_SERIAL.println("WARNING: raise both wheels off the ground before scanning.");
  TEST_SERIAL.println("scan lw +       left wheel, positive direction, step=1");
  TEST_SERIAL.println("scan lw -       left wheel, negative direction, step=1");
  TEST_SERIAL.println("scan rw +       right wheel, positive direction, step=1");
  TEST_SERIAL.println("scan rw -       right wheel, negative direction, step=1");
  TEST_SERIAL.println("scan lw + 2     optional step size: 1..10");
  TEST_SERIAL.println("set lw 10       manual raw command: -100..100");
  TEST_SERIAL.println("set rw -10      manual raw command: -100..100");
  TEST_SERIAL.println("read            read both wheel states");
  TEST_SERIAL.println("stop            emergency stop");
  TEST_SERIAL.println("help            show commands");
  // 关闭重复的阈值提示；阈值仍用于死区判定。
  // TEST_SERIAL.printf("Threshold: |speed| >= %.1f deg/s for %u samples\n",
  //                    MOVING_THRESHOLD_DEG_S, REQUIRED_MOVING_SAMPLES);
}

void startScan(MGServo* motor, const char* name, int direction, int step) {
  stopAll();
  scan.active = true;
  scan.motor = motor;
  scan.name = name;
  scan.direction = direction > 0 ? 1 : -1;
  scan.command = 0;
  scan.step = constrain(step, 1, 10);
  scan.movingSamples = 0;
  scan.stepStartMs = millis();
  scan.lastSampleMs = 0;
  TEST_SERIAL.printf("[SCAN] motor=%s direction=%c step=%d\n",
                     name, scan.direction > 0 ? '+' : '-', scan.step);
  TEST_SERIAL.println("motor,direction,command,iq_A,speed_deg_s");
}

void handleCommand(String line) {
  line.trim();
  if (line.isEmpty()) return;

  if (line.equalsIgnoreCase("stop")) {
    stopAll();
    TEST_SERIAL.println("[STOP] both commands are zero");
    return;
  }
  if (line.equalsIgnoreCase("help") || line == "?") {
    printHelp();
    return;
  }
  if (line.equalsIgnoreCase("read")) {
    const bool lok = leftMotor.sendCommandReadMotorState2();
    const bool rok = rightMotor.sendCommandReadMotorState2();
    TEST_SERIAL.printf("lw=%s iq=%+.5f A speed=%+.2f deg/s | "
                       "rw=%s iq=%+.5f A speed=%+.2f deg/s\n",
                       lok ? "OK" : "FAIL", leftMotor.getMotorIq(),
                       leftMotor.getMotorSpeed(), rok ? "OK" : "FAIL",
                       rightMotor.getMotorIq(), rightMotor.getMotorSpeed());
    return;
  }

  char motorToken[3] = {};
  char directionToken = 0;
  int value = 0;
  int count = sscanf(line.c_str(), "scan %2s %c %d", motorToken,
                     &directionToken, &value);
  if (count >= 2 && (directionToken == '+' || directionToken == '-')) {
    const char* name = nullptr;
    MGServo* motor = getMotor(motorToken, &name);
    if (!motor) {
      TEST_SERIAL.println("[ERROR] motor must be lw or rw");
      return;
    }
    startScan(motor, name, directionToken == '+' ? 1 : -1,
              count >= 3 ? value : DEFAULT_STEP);
    return;
  }

  count = sscanf(line.c_str(), "set %2s %d", motorToken, &value);
  if (count == 2) {
    const char* name = nullptr;
    MGServo* motor = getMotor(motorToken, &name);
    if (!motor) {
      TEST_SERIAL.println("[ERROR] motor must be lw or rw");
      return;
    }
    scan.active = false;
    value = constrain(value, -MAX_COMMAND, MAX_COMMAND);
    if (!motor->sendTorqueControlCommand(static_cast<int16_t>(value))) {
      TEST_SERIAL.println("[ERROR] communication failed; stopping");
      stopAll();
      return;
    }
    manualActive = value != 0;
    lastManualCommandMs = millis();
    TEST_SERIAL.printf("[MANUAL] %s command=%d iq=%+.5f A speed=%+.2f deg/s\n",
                       name, value, motor->getMotorIq(), motor->getMotorSpeed());
    return;
  }

  TEST_SERIAL.println("[ERROR] unknown command; enter help");
}

void updateScan() {
  if (!scan.active) return;
  const uint32_t now = millis();

  if (now - scan.lastSampleMs >= SAMPLE_INTERVAL_MS) {
    scan.lastSampleMs = now;
    if (!scan.motor->sendTorqueControlCommand(scan.command)) {
      TEST_SERIAL.println("[ERROR] communication failed; stopping");
      stopAll();
      return;
    }

    const float speed = scan.motor->getMotorSpeed();
    TEST_SERIAL.printf("%s,%c,%d,%+.5f,%+.2f\n", scan.name,
                       scan.direction > 0 ? '+' : '-', scan.command,
                       scan.motor->getMotorIq(), speed);

    if (fabsf(speed) >= MOVING_THRESHOLD_DEG_S) {
      ++scan.movingSamples;
    } else {
      scan.movingSamples = 0;
    }

    if (scan.movingSamples >= REQUIRED_MOVING_SAMPLES) {
      const int16_t result = scan.command;
      const float resultCurrent = scan.motor->getMotorIq();
      const float resultSpeed = speed;
      const char resultDirection = scan.direction > 0 ? '+' : '-';
      const char* resultName = scan.name;
      stopAll();
      TEST_SERIAL.printf(
          "[RESULT] motor=%s direction=%c deadzone_command=%d "
          "iq=%+.5f A speed=%+.2f deg/s\n",
          resultName, resultDirection, result, resultCurrent, resultSpeed);
      return;
    }
  }

  if (now - scan.stepStartMs >= STEP_DURATION_MS) {
    scan.stepStartMs = now;
    const int next = scan.command + scan.direction * scan.step;
    if (abs(next) > MAX_COMMAND) {
      TEST_SERIAL.println("[RESULT] no movement detected within command limit");
      stopAll();
      return;
    }
    scan.command = static_cast<int16_t>(next);
    scan.movingSamples = 0;
  }
}

}  // namespace WheelDeadzoneTest

void setup() {
  using namespace WheelDeadzoneTest;
  TEST_SERIAL.begin(115200);
  leftSerial.begin(MOTOR_BAUDRATE, SERIAL_8N1,
                   MOTOR1_RX_PIN, MOTOR1_TX_PIN);
  rightSerial.begin(MOTOR_BAUDRATE, SERIAL_8N1,
                    MOTOR2_RX_PIN, MOTOR2_TX_PIN);
  delay(500);
  stopAll();
  printHelp();
}

void loop() {
  using namespace WheelDeadzoneTest;
  while (TEST_SERIAL.available()) {
    const char ch = static_cast<char>(TEST_SERIAL.read());
    if (ch == '\r' || ch == '\n') {
      handleCommand(commandLine);
      commandLine = "";
    } else if (ch == '\b' || ch == 0x7f) {
      if (!commandLine.isEmpty()) commandLine.remove(commandLine.length() - 1);
    } else if (isPrintable(ch)) {
      commandLine += ch;
    }
  }
  updateScan();
  if (manualActive && millis() - lastManualCommandMs >= MANUAL_WATCHDOG_MS) {
    TEST_SERIAL.println("[WATCHDOG] manual command timeout; stopping");
    stopAll();
  }
}

#endif  // WHEEL_DEADZONE_TEST_H
