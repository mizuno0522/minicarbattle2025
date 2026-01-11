#include <Wire.h>
#include <VL53L0X.h>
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
uint8_t checksum_recv;

// ---- PWM LIMITS ----
const int STEER_LEFT_US   = 1100;
const int STEER_CENTER_US = 1500;
const int STEER_RIGHT_US  = 1900;
const int THROTTLE_REV_US     = 1100;
const int THROTTLE_NEUTRAL_US = 1500;
const int THROTTLE_FWD_US     = 1900;

// ---- Error counters ----
unsigned long frame_error_count = 0;
unsigned long checksum_error_count = 0;
unsigned long invalid_cmd_count = 0;

// ====================================
// ==== VL53L0X ToF SENSOR (I2C) ======
// ====================================

// XSHUT を連続ピンに割り当て（D2〜D6）
const int xshutPins[5] = {2, 3, 4, 5, 6};

// 割り当てる I2C アドレス
const uint8_t tofAddresses[5] = {0x30, 0x31, 0x32, 0x33, 0x34};

// VL53L0X インスタンス
VL53L0X tofSensors[5];

// 計測タイミング制御
unsigned long lastToFTime = 0;
const unsigned long tofInterval = 20;   // ms
int currentSensor = 0;

// ================================
// ==== HALL SENSOR (A0,A1,A2) ====
// ================================
const int hallPins[3] = {A0, A1, A2};

// ROS と同じ CW シーケンス
const uint8_t CW_SEQUENCE[6][3] = {
  {1,1,0},
  {1,0,0},
  {1,0,1},
  {0,0,1},
  {0,1,1},
  {0,1,0}
};

volatile uint8_t last_state[3];
volatile int step_delta = 0;

// ================================
// ==== PCINT 割り込み設定 ========
// ================================
void setupHallInterrupt() {
  PCICR |= (1 << PCIE1);  
  PCMSK1 |= (1 << PCINT8) | (1 << PCINT9) | (1 << PCINT10); 
}

inline void readHallState(uint8_t *buf) {
  buf[0] = digitalRead(hallPins[0]);
  buf[1] = digitalRead(hallPins[1]);
  buf[2] = digitalRead(hallPins[2]);
}

int findSequenceIndex(const uint8_t *state) {
  for (int i = 0; i < 6; i++) {
    if (CW_SEQUENCE[i][0] == state[0] &&
        CW_SEQUENCE[i][1] == state[1] &&
        CW_SEQUENCE[i][2] == state[2]) {
      return i;
    }
  }
  return -1;
}

ISR(PCINT1_vect) {
  uint8_t current_state[3];
  readHallState(current_state);

  int last_idx = findSequenceIndex(last_state);
  int curr_idx = findSequenceIndex(current_state);

  if (last_idx >= 0 && curr_idx >= 0) {
    int diff = (curr_idx - last_idx + 6) % 6;
    if (diff == 1)      step_delta++;
    else if (diff == 5) step_delta--;
  }

  last_state[0] = current_state[0];
  last_state[1] = current_state[1];
  last_state[2] = current_state[2];
}

// ================================
// ==== VL53L0X 初期化関数 ========
// ================================
void initToFSensors() {
  Wire.begin();

  // 全センサーを停止
  for (int i = 0; i < 5; i++) {
    pinMode(xshutPins[i], OUTPUT);
    digitalWrite(xshutPins[i], LOW);
  }
  delay(10);

  // 1つずつ起動してアドレス変更
  for (int i = 0; i < 5; i++) {
    digitalWrite(xshutPins[i], HIGH);
    delay(10);

    if (!tofSensors[i].init(true)) {
      continue;
    }

    tofSensors[i].setTimeout(50);
    tofSensors[i].setAddress(tofAddresses[i]);
    tofSensors[i].startContinuous(30);
  }
}

// ================================
// ==== 距離測定（VL53L0X, mm）===
// ================================
long measureToF(int sensorIndex) {
  uint16_t d = tofSensors[sensorIndex].readRangeContinuousMillimeters();
  if (tofSensors[sensorIndex].timeoutOccurred()) return 0xFFFF;
  return (long)d;
}

// ================================
// ==== バイナリ送信（XOR方式）====
// ================================
void sendBinaryFrame(byte channel, unsigned int value) {
  byte highByte = (value >> 8) & 0xFF;
  byte lowByte  = value & 0xFF;
  byte checksum = STX ^ channel ^ highByte ^ lowByte;

  Serial.write(STX);
  Serial.write(channel);
  Serial.write(highByte);
  Serial.write(lowByte);
  Serial.write(checksum);
  Serial.write(ETX);
}

// =========================
// ===== APPLY COMMAND =====
// =========================
void applyCommand(uint8_t cmd, uint16_t pwm) {
  pwm = constrain(pwm, 1000, 2000);
  if (cmd == 0x01) steering.writeMicroseconds(pwm);
  else if (cmd == 0x02) esc.writeMicroseconds(pwm);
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

  for (int i = 0; i < 3; i++) pinMode(hallPins[i], INPUT);

  readHallState((uint8_t*)last_state);
  setupHallInterrupt();

  initToFSensors();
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
    static uint8_t highByte, lowByte;

    switch (state) {
      case WAIT_STX:
        if (b == STX) state = READ_CMD;
        else frame_error_count++;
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
            if (cmd == 0x01 || cmd == 0x02) applyCommand(cmd, pwm);
            else invalid_cmd_count++;
          } else checksum_error_count++;
        } else frame_error_count++;

        state = WAIT_STX;
        break;
    }
  }

  unsigned long now = millis();

  // ====================================
  // === ToF SENSOR SENDING (5ch) ======
  // ====================================
  if (now - lastToFTime >= tofInterval) {
    lastToFTime = now;

    long dist_mm = measureToF(currentSensor);
    if (dist_mm <= 0) dist_mm = 0xFFFF;

    sendBinaryFrame(currentSensor + 1, (unsigned int)dist_mm);

    // デバッグ用テキスト出力
    //Serial.print("ToF[");
    //Serial.print(currentSensor);
    //Serial.print("] = ");
    //Serial.print(dist_mm);
    //Serial.println(" mm");

    currentSensor++;
    if (currentSensor >= 5) currentSensor = 0;
  }

  // ============================
  // === SEND STEP EVERY 50ms ===
  // ============================
  static unsigned long lastStepSendTime = 0;
  if (now - lastStepSendTime >= 50) {
    lastStepSendTime = now;

    int steps;
    noInterrupts();
    steps = step_delta;
    step_delta = 0;
    interrupts();

    if (steps != 0) {
      uint16_t s = (uint16_t)(steps & 0xFFFF);
      sendBinaryFrame(0x10, s);
    }
  }
}
