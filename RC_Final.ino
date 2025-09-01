/*
 * RC Controller TX - ESP32 (v2.3) - NRF24L01, 4 kênh, calib + deadzone + lọc ADC
 * Chân giữ nguyên:
 *  - NRF: CE=4, CSN=5, SCK=18, MOSI=23, MISO=19
 *  - Joystick: LX=35, LY=34, RX=32, RY=33
 *  - Buttons: B1=21, B2=22, B3=25, LED=2
 * Gửi payload RCData 100Hz: throttle(0..1000), roll/pitch/yaw(-500..500), button1..3, timestamp, checksum
 */

#include <Arduino.h>
#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// ==================== PINOUT ====================
#define CE_PIN 4
#define CSN_PIN 5
#define SCK_PIN 18
#define MOSI_PIN 23
#define MISO_PIN 19

#define LEFT_JOYSTICK_X 35  // Yaw
#define LEFT_JOYSTICK_Y 34  // Throttle
#define RIGHT_JOYSTICK_X 32 // Roll
#define RIGHT_JOYSTICK_Y 33 // Pitch

#define BUTTON_1 21
#define BUTTON_2 22
#define BUTTON_3 25
#define LED_PIN 2

// ==================== RADIO CONFIG ====================
#define CHANNEL     76
#define ADDRESS     "RC001"
#define POWER_LEVEL RF24_PA_MAX
#define DATA_RATE   RF24_250KBPS

// ==================== TIMING ====================
#define INPUT_READ_INTERVAL   10   // ms -> 100Hz
#define SEND_INTERVAL         10   // ms -> 100Hz
#define LED_UPDATE_INTERVAL   200  // ms -> 5Hz
#define DEBUG_INTERVAL        500  // ms -> 2Hz

// ==================== ADC CONFIG ====================
#define ADC_RES_BITS 12          // 0..4095
#define ADC_MAX 4095
#define ADC_CENTER 2048
#define DEADZONE_PERCENT 0.10f   // 10%

// Hướng trục (giữ như bản của bạn)
#define INVERT_LEFT_X   1  // yaw
#define INVERT_LEFT_Y   1  // throttle
#define INVERT_RIGHT_X  1  // roll
#define INVERT_RIGHT_Y  1  // pitch

// Calib min/center/max
int lxMin = 0, lxMax = ADC_MAX, lxCenter = ADC_CENTER;
int lyMin = 0, lyMax = ADC_MAX, lyCenter = ADC_CENTER;
int rxMin = 0, rxMax = ADC_MAX, rxCenter = ADC_CENTER;
int ryMin = 0, ryMax = ADC_MAX, ryCenter = ADC_CENTER;

bool calibMode = false;

RF24 radio(CE_PIN, CSN_PIN);

struct __attribute__((packed)) RCData {
  uint16_t throttle;  // 0..1000
  int16_t  roll;      // -500..500
  int16_t  pitch;     // -500..500
  int16_t  yaw;       // -500..500
  uint8_t  button1;   // 0/1
  uint8_t  button2;   // 0/1
  uint8_t  button3;   // 0/1
  uint32_t timestamp; // ms
  uint16_t checksum;  // sum bytes (except checksum)
};

static RCData rcData;
static volatile bool linkOk = false;

// ==================== HELPERS ====================
static inline int clampInt(int v, int lo, int hi) { return v<lo?lo:(v>hi?hi:v); }
static inline int applyInvert(int raw, bool invert) { return invert ? (ADC_MAX - raw) : raw; }

static inline uint16_t calcChecksum(const RCData *d) {
  uint16_t sum = 0;
  const uint8_t *p = reinterpret_cast<const uint8_t*>(d);
  for (size_t i = 0; i < sizeof(RCData) - sizeof(uint16_t); i++) sum += p[i];
  return sum;
}

// ---- ĐẶT mapLinear TRƯỚC mapCalib (fix lỗi khai báo) ----
static inline int mapLinear(int x, int inMin, int inMax, int outMin, int outMax) {
  long num = (long)(x - inMin) * (outMax - outMin);
  long den = (inMax - inMin);
  if (den == 0) return outMin; // tránh chia 0 nếu calib lỗi
  return (int)(outMin + (num / den));
}

// Map với calib + deadzone đối xứng quanh center
static inline int mapCalib(int x, int inMin, int inMax, int inCenter,
                           int outMin, int outMax, int outCenter) {
  int mapped = mapLinear(x, inMin, inMax, outMin, outMax);
  int deadzone = (int)(DEADZONE_PERCENT * (outMax - outMin) * 0.5f);
  if (abs(mapped - outCenter) < deadzone) return outCenter;
  return mapped;
}

static inline int readAnalogFiltered(int pin) {
  int sum = 0;
  for (int i = 0; i < 5; i++) { // average 5 mẫu
    sum += analogRead(pin);
    delayMicroseconds(100);
  }
  return sum / 5;
}

// ==================== INPUT READ ====================
static void readInputsOnce() {
  int lx = readAnalogFiltered(LEFT_JOYSTICK_X);
  int ly = readAnalogFiltered(LEFT_JOYSTICK_Y);
  int rx = readAnalogFiltered(RIGHT_JOYSTICK_X);
  int ry = readAnalogFiltered(RIGHT_JOYSTICK_Y);

  lx = applyInvert(lx, INVERT_LEFT_X);
  ly = applyInvert(ly, INVERT_LEFT_Y);
  rx = applyInvert(rx, INVERT_RIGHT_X);
  ry = applyInvert(ry, INVERT_RIGHT_Y);

  if (calibMode) {
    lxMin = min(lxMin, lx); lxMax = max(lxMax, lx); lxCenter = (lxMin + lxMax) / 2;
    lyMin = min(lyMin, ly); lyMax = max(lyMax, ly); lyCenter = (lyMin + lyMax) / 2;
    rxMin = min(rxMin, rx); rxMax = max(rxMax, rx); rxCenter = (rxMin + rxMax) / 2;
    ryMin = min(ryMin, ry); ryMax = max(ryMax, ry); ryCenter = (ryMin + ryMax) / 2;
    return;
  }

  int throttle = mapCalib(ly, lyMin, lyMax, lyCenter, 0, 1000, 0);     // 0..1000
  int roll     = mapCalib(rx, rxMin, rxMax, rxCenter, -500, 500, 0);   // -500..500
  int pitch    = mapCalib(ry, ryMin, ryMax, ryCenter, -500, 500, 0);
  int yaw      = mapCalib(lx, lxMin, lxMax, lxCenter, -500, 500, 0);

  rcData.throttle = (uint16_t)clampInt(throttle, 0, 1000);
  rcData.roll     = (int16_t) clampInt(roll,   -500, 500);
  rcData.pitch    = (int16_t) clampInt(pitch,  -500, 500);
  rcData.yaw      = (int16_t) clampInt(yaw,    -500, 500);

  rcData.button1 = (digitalRead(BUTTON_1) == LOW) ? 1 : 0;
  rcData.button2 = (digitalRead(BUTTON_2) == LOW) ? 1 : 0;
  rcData.button3 = (digitalRead(BUTTON_3) == LOW) ? 1 : 0;

  rcData.timestamp = millis();
  rcData.checksum  = 0;
  rcData.checksum  = calcChecksum(&rcData);
}

// ==================== TASKS ====================
static void inputTask(void *pt) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    readInputsOnce();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(INPUT_READ_INTERVAL));
  }
}

static void sendTask(void *pt) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    bool ok = radio.write(&rcData, sizeof(RCData));
    linkOk = ok;
    vTaskDelayUntil(&last, pdMS_TO_TICKS(SEND_INTERVAL));
  }
}

static void ledTask(void *pt) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    digitalWrite(LED_PIN, linkOk ? !digitalRead(LED_PIN) : LOW);
    vTaskDelayUntil(&last, pdMS_TO_TICKS(LED_UPDATE_INTERVAL));
  }
}

static void debugTask(void *pt) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    Serial.printf("TX | T:%u R:%d P:%d Y:%d | B:%d,%d,%d | sz:%u\n",
                  rcData.throttle, rcData.roll, rcData.pitch, rcData.yaw,
                  rcData.button1, rcData.button2, rcData.button3,
                  (unsigned)sizeof(RCData));
    int lx = readAnalogFiltered(LEFT_JOYSTICK_X);
    int ly = readAnalogFiltered(LEFT_JOYSTICK_Y);
    int rx = readAnalogFiltered(RIGHT_JOYSTICK_X);
    int ry = readAnalogFiltered(RIGHT_JOYSTICK_Y);
    Serial.printf("ADC Raw | LX:%d LY:%d RX:%d RY:%d | Calib LX[min=%d max=%d ctr=%d]\n",
                  lx, ly, rx, ry, lxMin, lxMax, lxCenter);
    vTaskDelayUntil(&last, pdMS_TO_TICKS(DEBUG_INTERVAL));
  }
}

// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);

  pinMode(BUTTON_1, INPUT_PULLUP);
  pinMode(BUTTON_2, INPUT_PULLUP);
  pinMode(BUTTON_3, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  analogReadResolution(ADC_RES_BITS);
  // (tùy chọn) analogSetAttenuation(ADC_11db);

  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CSN_PIN);
  if (!radio.begin()) {
    Serial.println("NRF init failed! Check wiring/power.");
    for (;;) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(300); }
  }

  radio.setPALevel(POWER_LEVEL);
  radio.setChannel(CHANNEL);
  radio.setDataRate(DATA_RATE);
  radio.setPayloadSize(sizeof(RCData));
  radio.setRetries(2, 5);
  radio.setAutoAck(true);
  radio.openWritingPipe((uint8_t*)ADDRESS);
  radio.stopListening();

  Serial.printf("TX Ready | Ch:%d | Addr:%s | Payload:%u bytes\n",
                CHANNEL, ADDRESS, (unsigned)sizeof(RCData));

  // Giữ BUTTON_3 khi bật nguồn để calib 10s
  if (digitalRead(BUTTON_3) == LOW) {
    calibMode = true;
    Serial.println("== Calib Mode 10s: di chuyển joystick full biên ==");
    uint32_t t0 = millis();
    while (millis() - t0 < 10000) { // 10s
      readInputsOnce(); // cập nhật min/max/center
      delay(5);
    }
    calibMode = false;
    // đảm bảo center nằm giữa
    lxCenter = (lxMin + lxMax) / 2;
    lyCenter = (lyMin + lyMax) / 2;
    rxCenter = (rxMin + rxMax) / 2;
    ryCenter = (ryMin + ryMax) / 2;
    Serial.printf("Calib Done | LX[%d,%d,%d] LY[%d,%d,%d] RX[%d,%d,%d] RY[%d,%d,%d]\n",
                  lxMin,lxMax,lxCenter, lyMin,lyMax,lyCenter, rxMin,rxMax,rxCenter, ryMin,ryMax,ryCenter);
  }

  xTaskCreatePinnedToCore(inputTask, "InputTask", 4096, NULL, 3, NULL, 0);
  xTaskCreatePinnedToCore(sendTask,  "SendTask",  4096, NULL, 4, NULL, 1);
  xTaskCreatePinnedToCore(ledTask,   "LedTask",   2048, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(debugTask, "DebugTask", 4096, NULL, 1, NULL, 1);
}

void loop() { vTaskDelete(NULL); }
