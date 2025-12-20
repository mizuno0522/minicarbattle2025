// Board: Arduino Nano
// Processor: ATmega328P (Old Bootloader)
// HC-SR04を複数接続して順番に距離測定し、バイナリフォーマットでUSBシリアル出力
// TRIG: D3,D5,D7,D9,D11
// ECHO: D4,D6,D8,D10,D12
// デバッグモード切替
//#define DEBUG   // コメントアウトすればバイナリ出力になる

const int trigPins[5] = {4, 6, 8, 10, 12};
const int echoPins[5] = {3, 5, 7, 9, 11};

void setup() {
  Serial.begin(115200);  // USBシリアル通信開始
  for (int i = 0; i < 5; i++) {
    pinMode(trigPins[i], OUTPUT);
    pinMode(echoPins[i], INPUT);
    digitalWrite(trigPins[i], LOW);
  }
}

long measureDistance(int trigPin, int echoPin) {
  // トリガーパルス送信
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // エコー時間計測
  long duration = pulseIn(echoPin, HIGH, 30000); // タイムアウト30ms

  // 距離計算 (音速約340m/s → 29.1µsで1cm往復)
  long distance = duration / 58;  // 単位: cm
  return distance;
}

void sendTextFrame(byte channel, unsigned int distance) {
  Serial.print("CH");
  Serial.print(channel);
  Serial.print(": ");
  if (distance == 0xFFFF) {
    Serial.println("測定不能");
  } else {
    Serial.print(distance);
    Serial.println(" cm");
  }
}

void sendBinaryFrame(byte channel, unsigned int distance) {
  byte stx = 0x02;
  byte etx = 0x03;
  byte highByte = (distance >> 8) & 0xFF;
  byte lowByte  = distance & 0xFF;
  byte checksum = (channel + highByte + lowByte) & 0xFF;

  Serial.write(stx);
  Serial.write(channel);
  Serial.write(highByte);
  Serial.write(lowByte);
  Serial.write(checksum);
  Serial.write(etx);
}

void loop() {
  for (int i = 0; i < 5; i++) {
    long dist = measureDistance(trigPins[i], echoPins[i]);
    if (dist == 0) {
      dist = 0xFFFF; // 測定不能時は0xFFFFを送信
    }
#ifdef DEBUG
    sendTextFrame(i + 1, (unsigned int)dist);
#else
    sendBinaryFrame(i + 1, (unsigned int)dist);
#endif
    delay(200); // センサー間の待ち時間
  }
#ifdef DEBUG
  Serial.println("---");
  delay(1000); // 1サイクルごとの待ち時間
#endif
}
