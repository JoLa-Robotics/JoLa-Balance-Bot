#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "driver/twai.h"

constexpr gpio_num_t CAN_TX = GPIO_NUM_5;
constexpr gpio_num_t CAN_RX = GPIO_NUM_4;
constexpr uint8_t MOTOR_ID = 0x7F;
constexpr uint8_t HOST_ID = 0xFD;
constexpr float MAX_SPEED = 100.0f;        // motor protocol limit, rad/s
constexpr float MAX_ANGLE = 3140.0f;      // absolute radians from motor zero
constexpr float ANGLE_SPEED = 100.0f;     // CSP speed limit, rad/s

// Motor speed and angle loop gains. Edit these, then upload the firmware.
constexpr float SPEED_KP = 6.0f;
constexpr float SPEED_KI = 0.02f;
constexpr float ANGLE_KP = 40.0f;
constexpr uint32_t SINE_UPDATE_MS = 20;
constexpr float MAX_SINE_SPEED = 50.0f; // motor speed limit, rad/s
constexpr uint32_t DEADBAND_UPDATE_MS = 20;
constexpr uint32_t DEADBAND_FEEDBACK_TIMEOUT_MS = 200;
constexpr float MAX_DEADBAND_ANGLE = 12.0f; // feedback spans only +/-4*pi rad
constexpr float DEADBAND_KP = 1.0f; // spring stiffness beyond an edge
constexpr float DEADBAND_KD = 0.05f;  // damping beyond an edge
constexpr float DEADBAND_ASSIST_TORQUE = 0; // Nm; 0 disables hand-motion assist
constexpr float DEADBAND_ASSIST_MIN_SPEED = 0.5f; // rad/s; ignore speed noise
constexpr float DEADBAND_ASSIST_SPEED_SCALE = 0.025f; // rad/s; smooth assist onset
constexpr float DEADBAND_ASSIST_EDGE_MARGIN = 0.025f; // rad; fade assist at edges

enum class MotorMode { Off, Speed, Angle, Deadband };
MotorMode mode = MotorMode::Off;
String input;
bool sineActive = false;
float sineAmplitude = 0.0f;
uint32_t sinePeriodMs = 0;
uint32_t sineStartedMs = 0;
uint32_t lastSineUpdateMs = 0;
float deadbandAngle = 0.0f;
float motorAngle = 0.0f;
float motorSpeed = 0.0f;
uint32_t lastMotorFeedbackMs = 0;
uint32_t lastDeadbandUpdateMs = 0;
bool motorAngleValid = false;

bool isMotorFeedback(const twai_message_t &rx) {
  return rx.extd && rx.data_length_code == 8 &&
         ((rx.identifier >> 24) & 0x1F) == 2 &&
         ((rx.identifier >> 8) & 0xFF) == MOTOR_ID &&
         (rx.identifier & 0xFF) == HOST_ID;
}

void updateMotorFeedback(const twai_message_t &rx) {
  uint16_t angleRaw = (uint16_t(rx.data[0]) << 8) | rx.data[1];
  uint16_t speedRaw = (uint16_t(rx.data[2]) << 8) | rx.data[3];
  motorAngle = -4.0f * PI + 8.0f * PI * angleRaw / 65535.0f;
  motorSpeed = -50.0f + 100.0f * speedRaw / 65535.0f;
  lastMotorFeedbackMs = millis();
  motorAngleValid = true;
}

uint32_t canId(uint8_t type, uint16_t dataField) {
  return (uint32_t(type) << 24) |
         (uint32_t(dataField) << 8) |
         MOTOR_ID;
}

bool sendFrame(uint8_t type, uint16_t dataField, const uint8_t data[8]) {
  twai_message_t msg = {};
  msg.identifier = canId(type, dataField);
  msg.extd = 1;
  msg.data_length_code = 8;
  memcpy(msg.data, data, 8);

  esp_err_t result = twai_transmit(&msg, pdMS_TO_TICKS(20));
  if (result != ESP_OK) {
    Serial.printf("CAN transmit failed: %d\n", int(result));
    return false;
  }
  return true;
}

bool sendSimple(uint8_t type) {
  const uint8_t data[8] = {};
  return sendFrame(type, HOST_ID, data);
}

uint16_t encodeControl(float value, float minimum, float maximum) {
  value = constrain(value, minimum, maximum);
  return uint16_t(lroundf((value - minimum) * 65535.0f /
                          (maximum - minimum)));
}

bool sendDeadbandControl() {
  float target = 0.0f;
  float kp = 0.0f;
  float kd = 0.0f;
  float assistTorque = 0.0f;
  if (motorAngle > deadbandAngle) {
    target = deadbandAngle;
    kp = DEADBAND_KP;
    kd = DEADBAND_KD;
  } else if (motorAngle < -deadbandAngle) {
    target = -deadbandAngle;
    kp = DEADBAND_KP;
    kd = DEADBAND_KD;
  } else {
    // Follow hand motion only while well inside the free range. The assist
    // fades to zero near an edge, where the spring must take over.
    const float speed = fabsf(motorSpeed);
    if (speed > DEADBAND_ASSIST_MIN_SPEED) {
      const float moving = (speed - DEADBAND_ASSIST_MIN_SPEED) /
          (speed - DEADBAND_ASSIST_MIN_SPEED + DEADBAND_ASSIST_SPEED_SCALE);
      const float margin = fminf(DEADBAND_ASSIST_EDGE_MARGIN,
                                  deadbandAngle * 0.5f);
      const float edge = constrain((deadbandAngle - fabsf(motorAngle)) /
                                      margin, 0.0f, 1.0f);
      assistTorque = copysignf(DEADBAND_ASSIST_TORQUE * moving * edge,
                               motorSpeed);
    }
  }

  const uint16_t position = encodeControl(target, -4.0f * PI, 4.0f * PI);
  const uint16_t velocity = encodeControl(0.0f, -50.0f, 50.0f);
  const uint16_t pGain = encodeControl(kp, 0.0f, 500.0f);
  const uint16_t dGain = encodeControl(kd, 0.0f, 5.0f);
  uint8_t data[8] = {
      uint8_t(position >> 8), uint8_t(position),
      uint8_t(velocity >> 8), uint8_t(velocity),
      uint8_t(pGain >> 8), uint8_t(pGain),
      uint8_t(dGain >> 8), uint8_t(dGain)};
  const uint16_t torque = encodeControl(assistTorque, -120.0f, 120.0f);
  return sendFrame(1, torque, data); // Type 1: operation control
}

bool writeByte(uint16_t index, uint8_t value) {
  uint8_t data[8] = {};
  data[0] = index & 0xFF;
  data[1] = index >> 8;
  data[4] = value;
  return sendFrame(0x12, HOST_ID, data);  // Type 18: parameter write
}

bool writeFloat(uint16_t index, float value) {
  uint8_t data[8] = {};
  data[0] = index & 0xFF;
  data[1] = index >> 8;

  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  for (int i = 0; i < 4; ++i) {
    data[4 + i] = (bits >> (8 * i)) & 0xFF;
  }
  return sendFrame(0x12, HOST_ID, data);
}

bool writeMotorGains() {
  bool ok = writeFloat(0x701F, SPEED_KP);
  if (ok) ok = writeFloat(0x7020, SPEED_KI);
  if (ok) ok = writeFloat(0x701E, ANGLE_KP);
  return ok;
}

bool readParameter(uint16_t index) {
  uint8_t data[8] = {};
  data[0] = index & 0xFF;
  data[1] = index >> 8;
  return sendFrame(0x11, HOST_ID, data);
}

bool waitForMotorState(uint8_t expected, uint32_t timeoutMs = 200) {
  uint32_t started = millis();
  twai_message_t rx = {};
  while (millis() - started < timeoutMs) {
    if (twai_receive(&rx, pdMS_TO_TICKS(10)) != ESP_OK) continue;
    if (!isMotorFeedback(rx)) continue;
    uint8_t state = (rx.identifier >> 22) & 0x03;
    uint8_t faults = (rx.identifier >> 16) & 0x3F;
    Serial.printf("Motor state=%u faults=0x%02X\n", state, faults);
    if (faults != 0) return false;
    if (state == expected) {
      updateMotorFeedback(rx);
      return true;
    }
  }
  Serial.printf("No confirmation of motor state %u\n", expected);
  return false;
}

void stopMotor() {
  sineActive = false;
  if (mode == MotorMode::Speed) writeFloat(0x700A, 0.0f);
  sendSimple(4);  // Type 4: stop
  mode = MotorMode::Off;
  Serial.println("Stop requested");
}

bool enableDeadbandMode(float angle) {
  if (mode != MotorMode::Deadband) {
    if (mode != MotorMode::Off) {
      stopMotor();
      if (!waitForMotorState(0)) return false;
    }

    motorAngleValid = false;
    bool ok = writeByte(0x7005, 0); // operation control mode
    if (ok) ok = sendSimple(3);
    if (ok) ok = waitForMotorState(2);
    if (!ok || !motorAngleValid) {
      stopMotor();
      return false;
    }
    mode = MotorMode::Deadband;
  }

  deadbandAngle = angle;
  lastDeadbandUpdateMs = millis();
  if (!sendDeadbandControl()) {
    stopMotor();
    return false;
  }
  return true;
}

bool enableSpeedMode() {
  if (mode == MotorMode::Speed) return true;
  if (mode != MotorMode::Off) {
    stopMotor();
    if (!waitForMotorState(0)) return false;
  }

  bool ok = writeByte(0x7005, 2);        // run_mode = speed mode
  if (ok) ok = sendSimple(3);             // Type 3: enable
  if (ok) ok = waitForMotorState(2);
  if (ok) ok = writeFloat(0x700A, 0.0f); // initial speed

  if (!ok) {
    stopMotor();
    return false;
  }
  mode = MotorMode::Speed;
  return true;
}

bool moveToAngle(float angle) {
  if (mode != MotorMode::Angle) {
    if (mode != MotorMode::Off) {
      stopMotor();
      if (!waitForMotorState(0)) return false;
    }

    bool ok = writeByte(0x7005, 5);                 // run_mode = CSP position mode
    if (ok) ok = writeFloat(0x7017, ANGLE_SPEED);   // speed limit, rad/s
    if (ok) ok = writeFloat(0x7016, angle);         // preload target
    if (ok) ok = sendSimple(3);                      // enable
    if (ok) ok = waitForMotorState(2);
    if (!ok) {
      stopMotor();
      return false;
    }
    mode = MotorMode::Angle;
  }

  if (!writeFloat(0x7016, angle)) {
    stopMotor();
    return false;
  }
  return true;
}

bool parseFloatCommand(const String &line, size_t prefixLength,
                       float limit, float &value) {
  String argument = line.substring(prefixLength);
  char *end = nullptr;
  value = strtof(argument.c_str(), &end);
  return end != argument.c_str() && *end == '\0' &&
         isfinite(value) && fabsf(value) <= limit;
}

bool parseSineCommand(const String &line, float &amplitude, float &period) {
  String args = line.substring(5);
  const char *cursor = args.c_str();
  char *end = nullptr;
  amplitude = strtof(cursor, &end);
  if (end == cursor) return false;
  cursor = end;
  period = strtof(cursor, &end);
  if (end == cursor) return false;
  while (*end == ' ') ++end;
  return *end == '\0' && isfinite(amplitude) && isfinite(period) &&
         amplitude > 0.0f && amplitude <= MAX_ANGLE &&
         period >= 0.2f && period <= 120.0f &&
         (2.0f * PI * amplitude / period) <= MAX_SINE_SPEED;
}

void handleCommand(String line) {
  line.trim();

  if (line == "help") {
    Serial.println("Commands: ping | status | enable | speed <rad/s> | angle <rad> | sine <amplitude_rad> <period_s> | deadband <angle_rad> | stop | help");
  } else if (line == "ping") {
    sendSimple(0);  // Type 0: request device ID
  } else if (line == "status") {
    readParameter(0x7005); // run mode
    readParameter(0x7018); // current limit
    readParameter(0x701C); // bus voltage
    readParameter(0x700A); // requested speed
  } else if (line == "enable") {
    if (enableSpeedMode()) Serial.println("Speed mode enabled; check motor feedback");
  } else if (line == "stop") {
    stopMotor();
  } else if (line.startsWith("speed ")) {
    if (mode != MotorMode::Speed) {
      Serial.println("Use 'enable' first");
      return;
    }

    float speed;
    if (!parseFloatCommand(line, 6, MAX_SPEED, speed)) {
      Serial.printf("Enter a speed from -%.1f to %.1f rad/s\n", MAX_SPEED, MAX_SPEED);
      return;
    }

    if (!writeFloat(0x700A, speed)) {
      stopMotor();
      return;
    }
    Serial.printf("Speed requested: %.2f rad/s\n", speed);
  } else if (line.startsWith("angle ")) {
    float angle;
    if (!parseFloatCommand(line, 6, MAX_ANGLE, angle)) {
      Serial.println("Enter an absolute angle from -3.14 to 3.14 rad");
      return;
    }
    sineActive = false;
    if (moveToAngle(angle)) {
      Serial.printf("Angle requested: %.2f rad\n", angle);
    }
  } else if (line.startsWith("sine ")) {
    float amplitude, period;
    if (!parseSineCommand(line, amplitude, period)) {
      Serial.println("Use: sine <amplitude_rad> <period_s>; peak speed must be <= 50 rad/s");
      return;
    }
    sineActive = false;
    if (!moveToAngle(0.0f)) return;
    sineAmplitude = amplitude;
    sinePeriodMs = uint32_t(lroundf(period * 1000.0f));
    sineStartedMs = millis();
    lastSineUpdateMs = sineStartedMs;
    sineActive = true;
    Serial.printf("Sine: +/-%.2f rad, period %.2f s; 'stop' to end\n",
                  amplitude, period);
  } else if (line.startsWith("deadband ")) {
    float angle;
    if (!parseFloatCommand(line, 9, MAX_DEADBAND_ANGLE, angle) || angle <= 0.0f) {
      Serial.printf("Enter a deadband angle above 0 and at most %.1f rad\n",
                    MAX_DEADBAND_ANGLE);
      return;
    }
    sineActive = false;
    if (enableDeadbandMode(angle)) {
      Serial.printf("Deadband: free within +/-%.2f rad of motor zero; 'stop' to end\n",
                    angle);
    }
  } else if (line.length()) {
    Serial.println("Unknown command; type 'help'");
  }
}

void setup() {
  Serial.begin(115200);

  twai_general_config_t general =
      TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_NORMAL);
  twai_timing_config_t timing = TWAI_TIMING_CONFIG_1MBITS();
  twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&general, &timing, &filter) != ESP_OK ||
      twai_start() != ESP_OK) {
    Serial.println("Failed to start CAN");
    return;
  }

  delay(500); // Give the motor time to boot before its one-time gain writes.
  if (!writeMotorGains()) Serial.println("Gain writes failed; check CAN connection");
  Serial.println("EduLite05 terminal ready. Type 'help'.");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      Serial.println();
      handleCommand(input);
      input = "";
    } else if (c == '\b' || c == 127) {
      if (input.length()) {
        input.remove(input.length() - 1);
        Serial.print("\b \b");
      }
    } else if (c >= 32 && c <= 126 && input.length() < 64) {
      input += c;
      Serial.write(c);
    }
  }

  twai_message_t rx = {};
  while (twai_receive(&rx, 0) == ESP_OK) {
    uint8_t type = (rx.identifier >> 24) & 0x1F;
    static uint32_t lastMotionFeedbackPrintMs = 0;
    if (isMotorFeedback(rx)) {
      updateMotorFeedback(rx);
      if (mode == MotorMode::Deadband &&
          (((rx.identifier >> 22) & 0x03) != 2 ||
           ((rx.identifier >> 16) & 0x3F) != 0)) {
        Serial.println("Deadband motor state or fault changed; stopping");
        stopMotor();
      }
    }
    if ((sineActive || mode == MotorMode::Deadband) && rx.extd && type == 2 &&
        millis() - lastMotionFeedbackPrintMs < 250) continue;
    if ((sineActive || mode == MotorMode::Deadband) && type == 2)
      lastMotionFeedbackPrintMs = millis();
    Serial.printf("RX ID=%08lX data=", (unsigned long)rx.identifier);
    for (int i = 0; i < rx.data_length_code; ++i) {
      Serial.printf("%02X ", rx.data[i]);
    }
    Serial.println();

    if (rx.extd && type == 2 && rx.data_length_code == 8) {
      uint8_t motorId = (rx.identifier >> 8) & 0xFF;
      uint8_t state = (rx.identifier >> 22) & 0x03;
      uint8_t faults = (rx.identifier >> 16) & 0x3F;
      uint16_t speedRaw = (uint16_t(rx.data[2]) << 8) | rx.data[3];
      float speed = -50.0f + 100.0f * speedRaw / 65535.0f;
      Serial.printf("Motor %02X: state=%u faults=0x%02X speed=%.2f rad/s\n",
                    motorId, state, faults, speed);
    } else if (rx.extd && type == 0x11 && rx.data_length_code == 8) {
      uint16_t index = uint16_t(rx.data[0]) | (uint16_t(rx.data[1]) << 8);
      if (index == 0x7005) {
        Serial.printf("run_mode=%u\n", rx.data[4]);
      } else if (index == 0x700A || index == 0x7018 || index == 0x701C) {
        uint32_t bits = uint32_t(rx.data[4]) | (uint32_t(rx.data[5]) << 8) |
                        (uint32_t(rx.data[6]) << 16) | (uint32_t(rx.data[7]) << 24);
        float value;
        memcpy(&value, &bits, sizeof(value));
        Serial.printf("parameter 0x%04X = %.3f\n", index, value);
      }
    }
  }

  uint32_t now = millis();
  if (sineActive && now - lastSineUpdateMs >= SINE_UPDATE_MS) {
    lastSineUpdateMs = now;
    float phase = 2.0f * PI * float((now - sineStartedMs) % sinePeriodMs) /
                  float(sinePeriodMs);
    if (!moveToAngle(sineAmplitude * sinf(phase))) {
      sineActive = false;
    }
  }
  if (mode == MotorMode::Deadband &&
      now - lastDeadbandUpdateMs >= DEADBAND_UPDATE_MS) {
    lastDeadbandUpdateMs = now;
    if (!motorAngleValid ||
        now - lastMotorFeedbackMs > DEADBAND_FEEDBACK_TIMEOUT_MS) {
      Serial.println("Deadband feedback timeout; stopping motor");
      stopMotor();
    } else if (!sendDeadbandControl()) {
      stopMotor();
    }
  }
}
