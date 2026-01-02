#include <Servo.h>

// =========================
// ==== PWM CONTROL PART ===
// =========================

Servo esc;
Servo steering;

const uint8_t STX = 0x02;
const uint8_t ETX = 0x03;

enum State {
  WAIT_STX,
  READ_CMD,
  READ_HIGH,
  READ_LOW,
  READ_CHECKSUM,
  WAIT_ETX
};

State state = WAIT_STX;

uint8_t cmd;
int8_t ctrl_value;
uint8_t checksum_recv;

// ---- PWM LIMITS ----
// Steering
const int STEER_LEFT_US   = 1100;
const int STEER_CENTER_US = 1500;
const int STEER_RIGHT_US  = 1900;
// Throttle (ESC)
const int THROTTLE_REV_US     = 1100;
const int THROTTLE_NEUTRAL_US = 1500;
const int THROTTLE_FWD_US     = 1900;

// ---- Error counters ----
unsigned long frame_error_count = 0;
unsigned long checksum_error_count = 0;
unsigned long invalid_cmd_count = 0;

// ================================
// ==== ULTRASONIC SENSOR PART ====
// ================================
// TRIG: 2,4,6,8,10
// ECHO: 3,5,7,9,11
const int trigPins[5] = {3, 5, 7, 9, 11};
const int echoPins[5] = {2, 4, 6, 8, 10};
unsigned long lastUltrasonicTime = 0;
const unsigned long ultrasonicInterval = 30;  // 30msごとに1つ測定
int currentSensor = 0;

// ================================
// ==== 距離測定（mm単位） ====
// ================================
long measureDistance(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long duration = pulseIn(echoPin, HIGH, 30000);
  // duration[μs] → mm
  // 距離(mm) = duration * 0.1715
  long distance_mm = duration * 1715L / 10000L;
  return distance_mm;
}

// ================================
// ==== ソナー送信（XOR方式） ====
// ================================
void sendBinaryFrame(byte channel, unsigned int distance_mm) {
  byte stx = STX;
  byte etx = ETX;
  byte highByte = (distance_mm >> 8) & 0xFF;
  byte lowByte  = distance_mm & 0xFF;

  // XOR チェックサム
  byte checksum = stx ^ channel ^ highByte ^ lowByte;
  Serial.write(stx);
  Serial.write(channel);
  Serial.write(highByte);
  Serial.write(lowByte);
  Serial.write(checksum);
  Serial.write(etx);
}

// =========================
// ===== APPLY COMMAND =====
// =========================

void applyCommand(uint8_t cmd, uint16_t pwm) {
  // 安全のため範囲制限
  pwm = constrain(pwm, 1000, 2000);
  if (cmd == 0x01) {
    steering.writeMicroseconds(pwm);
  }
  else if (cmd == 0x02) {
    esc.writeMicroseconds(pwm);
  }
}

// =========================
// ========= SETUP =========
// =========================

void setup() {
  Serial.begin(115200);
  steering.attach(12);
  esc.attach(13);
  steering.writeMicroseconds(STEER_CENTER_US);
  esc.writeMicroseconds(THROTTLE_NEUTRAL_US);
  for (int i = 0; i < 5; i++) {
    pinMode(trigPins[i], OUTPUT);
    pinMode(echoPins[i], INPUT);
    digitalWrite(trigPins[i], LOW);
  }
}

// =========================
// ========= LOOP ==========
// =========================

void loop() {

  // ============================
  // === PWM CONTROL RECEIVE ====
  // ============================
  while (Serial.available()) {
    uint8_t b = Serial.read();
    uint8_t highByte, lowByte;
    switch (state) {
      case WAIT_STX:
        if (b == STX) {
          state = READ_CMD;
        } else {
          frame_error_count++;
        }
        break;
      case READ_CMD:
        cmd = b;
        state = READ_HIGH;
        break;
      case READ_HIGH:
        highByte = b;
        state = READ_LOW;
        break;
      case READ_LOW:
        lowByte = b;
        state = READ_CHECKSUM;
        break;
      case READ_CHECKSUM:
        checksum_recv = b;
        state = WAIT_ETX;
        break;
      case WAIT_ETX:
        if (b == ETX) {
          uint16_t pwm = ((uint16_t)highByte << 8) | lowByte;
          uint8_t checksum_calc = STX ^ cmd ^ highByte ^ lowByte;
          if (checksum_calc == checksum_recv) {
            if (cmd == 0x01 || cmd == 0x02) {
              applyCommand(cmd, pwm);
            } else {
              invalid_cmd_count++;
            }
          } else {
            checksum_error_count++;
          }
        } else {
          frame_error_count++;
        }
        state = WAIT_STX;
        break;
    }
  }

  // ==================================
  // === ULTRASONIC SENSOR SENDING ====
  // ==================================
  unsigned long now = millis();
  if (now - lastUltrasonicTime >= ultrasonicInterval) {
    lastUltrasonicTime = now;
    long dist_mm = measureDistance(trigPins[currentSensor], echoPins[currentSensor]);
    if (dist_mm == 0) dist_mm = 0xFFFF;
#if 1
    sendBinaryFrame(currentSensor + 1, (unsigned int)dist_mm);
#else
    // === デバッグ表示 ===
    Serial.print("Sensor ");
    Serial.print(currentSensor);
    Serial.print(" : ");
    Serial.print(dist_mm);
    Serial.println(" mm");
#endif
    currentSensor++;
    if (currentSensor >= 5) currentSensor = 0;
  }
}
