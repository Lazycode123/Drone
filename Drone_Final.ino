/*
 * LgC Drone Firmware v2.6-yawOnly - ESP32 FreeRTOS (Arduino IDE)
 * - PWM ESC qua ESP-IDF LEDC @50Hz (1–2ms), ép DẢI CHUNG cho cả 4 ESC
 * - Roll/Pitch: RC-direct (không PID); Yaw: PID rate hold từ gyroZ
 * - Attitude từ MPU9250 (complementary) để debug/tiện mở lại PID sau này
 * - NRF24 RC (payload giống TX v2.3), OLED SH1106
 * - Không BNO; BMP280 chỉ log
 * Mapping X-quad: M1 FL(CCW)=GPIO18, M2 FR(CW)=GPIO19, M3 BR(CCW)=GPIO25, M4 BL(CW)=GPIO26
 */

#include <Arduino.h>
#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <Wire.h>
#include <HardwareSerial.h>
#include <math.h>
#include <U8g2lib.h>
#include "driver/ledc.h"

// ==================== PINOUT ====================
// NRF24L01 (SPI)
#define CE_PIN   4
#define CSN_PIN  5
#define SCK_PIN  14
#define MOSI_PIN 23
#define MISO_PIN 27

// GPS NEO-6M (UART2)
#define GPS_RX 16
#define GPS_TX 17

// I2C (GY-91 + OLED)
#define I2C_SDA 21
#define I2C_SCL 22

// ESC PWM (GIỮ NGUYÊN THEO PCB)
#define ESC1_PIN 18    // Motor1: Front Left (CCW)
#define ESC2_PIN 19    // Motor3: Front Right (CW)
#define ESC3_PIN 25    // Motor2: Back Right (CCW)
#define ESC4_PIN 26    // Motor4: Back Left (CW)

// LED Status
#define STATUS_LED 2

// ==================== NRF CONFIG ====================
#define CHANNEL     76
#define ADDRESS     "RC001"
#define POWER_LEVEL RF24_PA_MAX
#define DATA_RATE   RF24_250KBPS

// ==================== LOOP TIMING ====================
#define SENSOR_READ_INTERVAL     5    // ms (200 Hz)
#define PID_UPDATE_INTERVAL      5    // ms (200 Hz)
#define MOTOR_UPDATE_INTERVAL    5    // ms (200 Hz)
#define GPS_READ_INTERVAL        100  // ms (10 Hz)
#define DISPLAY_UPDATE_INTERVAL  100  // ms (10 Hz)
#define RC_CHECK_INTERVAL        10   // ms (100 Hz)

// ==================== PID GAINS ====================
// Roll/Pitch PID tắt hoàn toàn (outputs = 0). Chỉ dùng Yaw PID (rate).
#define PID_YAW_KP   3.0f
#define PID_YAW_KI   0.12f
#define PID_YAW_KD   0.80f

// ==================== ESC COMMON RANGE ====================
#define ESC_COMMON_MIN_US  1000   // MIN chung
#define ESC_COMMON_MAX_US  2000   // MAX chung

// Sàn nổ máy chung: mọi motor sẽ không thấp hơn ngưỡng này khi đã ARM
#define MOTOR_START_US     1150   // chỉnh 1140–1180 nếu cần

// ARM-kick ngắn (tự động, không phải "mode"): giúp vượt deadband đồng đều
#define ARM_KICK_US        1250
#define ARM_KICK_MS        130

// (tuỳ chọn) Trim vi sai nếu vẫn lệch nhẹ sau khi ép dải chung
int16_t escTrimUs[4] = { 0, 0, 0, 0 }; // {M1 FL, M2 FR, M3 BR, M4 BL}

// ==================== DRONE CONFIG ====================
#define THROTTLE_DEADZONE 0.05f
#define DEADZONE_PERCENT  0.10f
#define YAW_DEADZONE      80
#define LPF_ALPHA         0.95f

// ===== ORIENTATION / RC SIGN FIX =====
#define ORIENT_ROLL_SIGN   (+1)
#define ORIENT_PITCH_SIGN  (-1)   // nếu nhấc lên bị ngửa, -1 thường đúng
#define ORIENT_YAW_SIGN    (+1)

#define RC_ROLL_SIGN    (+1)
#define RC_PITCH_SIGN   (+1)      // nếu đẩy pitch lên mà mũi ngửa -> đổi thành -1
#define RC_YAW_SIGN     (+1)

// ==================== RC CALIB (khớp TX v2.3) ====================
int16_t throttleMin = 0, throttleMax = 1000, throttleCenter = 0;
int16_t rollMin = -500, rollMax = 500, rollCenter = 0;
int16_t pitchMin = -500, pitchMax = 500, pitchCenter = 0;
int16_t yawMin = -500, yawMax = 500, yawCenter = 0;

// ==================== DATA STRUCTS ====================
struct __attribute__((packed)) RCData {
  uint16_t throttle;   // 0..1000
  int16_t  roll;       // -500..500
  int16_t  pitch;      // -500..500
  int16_t  yaw;        // -500..500
  uint8_t  button1;
  uint8_t  button2;
  uint8_t  button3;
  uint32_t timestamp;
  uint16_t checksum;
};

struct SensorData {
  // MPU9250
  float accelX, accelY, accelZ; // g
  float gyroX,  gyroY,  gyroZ;  // deg/s
  float temp;

  // BMP280 (log)
  float pressure, altitude, temperature;

  // GPS (tùy)
  float gpsLat, gpsLon, gpsAltitude;
  uint8_t gpsSatellites; bool gpsValid;

  uint32_t timestamp;
};

struct PIDData {
  // chỉ dùng yaw
  float yawSetpoint;
  float yawOutput;
  float yawIntegral, yawDerivative, yawPrevError;
  uint32_t timestamp;
};

struct MotorOutput {
  uint16_t motor1, motor2, motor3, motor4;
  bool armed;
  uint32_t timestamp;
};

// ==================== GLOBALS ====================
RF24 radio(CE_PIN, CSN_PIN);
HardwareSerial GPSSerial(2);
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

TaskHandle_t sensorTaskHandle=NULL, pidTaskHandle=NULL, motorTaskHandle=NULL, gpsTaskHandle=NULL, displayTaskHandle=NULL, rcCheckTaskHandle=NULL;
QueueHandle_t sensorQueue=NULL, pidQueue=NULL, motorQueue=NULL;
SemaphoreHandle_t i2cMutex=NULL, pidMutex=NULL, displayMutex=NULL;

RCData rcData = {0};
SensorData sensorData = {0};
PIDData pidData = {0};
MotorOutput motorOutput = {0};

volatile bool droneArmed=false;
volatile bool rcConnected=false;
volatile uint32_t lastRCTime=0;
volatile uint32_t rcTimeout=1000; // ms

float yawKp=PID_YAW_KP, yawKi=PID_YAW_KI, yawKd=PID_YAW_KD;

// Attitude từ MPU9250 (để debug/mở lại PID sau): chỉ lưu cho tham chiếu
volatile float attRollDeg=0.0f, attPitchDeg=0.0f;
volatile float gyroZ_dps=0.0f;

// ==================== HELPERS ====================
static inline uint16_t calcChecksum(const RCData* d){
  uint16_t s=0; const uint8_t* p=(const uint8_t*)d;
  for(size_t i=0;i<sizeof(RCData)-2;i++) s+=p[i];
  return s;
}
static inline bool validateRCData(const RCData* d){ return calcChecksum(d)==d->checksum; }

static inline float mapFloat(float x,float in_min,float in_max,float out_min,float out_max){
  return (x-in_min)*(out_max-out_min)/(in_max-in_min)+out_min;
}
static inline float constrainFloat(float x,float mn,float mx){ return x<mn?mn:(x>mx?mx:x); }
static inline float lpf(float in,float prev,float a=LPF_ALPHA){ return a*prev+(1-a)*in; }

// ==================== LEDC (ESP-IDF) ====================
#define ESC_FREQ_HZ           50
#define ESC_TIMER_BITS        LEDC_TIMER_16_BIT
#define ESC_TIMER             LEDC_TIMER_0
#define ESC_SPEEDMODE         LEDC_LOW_SPEED_MODE
static const ledc_channel_t ESC_LEDCC[4] = {
  LEDC_CHANNEL_0, LEDC_CHANNEL_1, LEDC_CHANNEL_2, LEDC_CHANNEL_3
};
static const int ESC_PINS[4] = { ESC1_PIN, ESC2_PIN, ESC3_PIN, ESC4_PIN };

static inline void escWriteUS(int ch, uint16_t us){
  // clamp theo dải CHUNG tại điểm xuất PWM
  if(us < ESC_COMMON_MIN_US) us = ESC_COMMON_MIN_US;
  if(us > ESC_COMMON_MAX_US) us = ESC_COMMON_MAX_US;
  const uint32_t maxd = (1UL << 16) - 1;
  uint32_t duty = (uint32_t)((uint64_t)us * maxd / 20000UL); // us/20000 * max
  ledc_set_duty(ESC_SPEEDMODE, ESC_LEDCC[ch], duty);
  ledc_update_duty(ESC_SPEEDMODE, ESC_LEDCC[ch]);
}

void initESCs_LEDC(){
  ledc_timer_config_t tcfg = {};
  tcfg.speed_mode      = ESC_SPEEDMODE;
  tcfg.timer_num       = ESC_TIMER;
  tcfg.duty_resolution = ESC_TIMER_BITS;
  tcfg.freq_hz         = ESC_FREQ_HZ;
  tcfg.clk_cfg         = LEDC_AUTO_CLK;
  ledc_timer_config(&tcfg);

  for(int i=0;i<4;i++){
    ledc_channel_config_t ccfg = {};
    ccfg.gpio_num   = ESC_PINS[i];
    ccfg.speed_mode = ESC_SPEEDMODE;
    ccfg.channel    = ESC_LEDCC[i];
    ccfg.intr_type  = LEDC_INTR_DISABLE;
    ccfg.timer_sel  = ESC_TIMER;
    ccfg.duty       = 0;
    ccfg.hpoint     = 0;
    ledc_channel_config(&ccfg);
  }

  // Về MIN CHUNG ổn định trước khi bay
  for(int i=0;i<4;i++) escWriteUS(i, ESC_COMMON_MIN_US);
  delay(3000);
}

void initESCs(){
  Serial.println("=== ESC INIT (LEDC 50Hz - ESP-IDF) ===");
  pinMode(ESC1_PIN, OUTPUT); pinMode(ESC2_PIN, OUTPUT);
  pinMode(ESC3_PIN, OUTPUT); pinMode(ESC4_PIN, OUTPUT);
  initESCs_LEDC();
  Serial.println("ESCs initialized @50Hz (MIN=ESC_COMMON_MIN_US).");
}

// ==================== GY-91 (MPU9250 + BMP280) ====================
void initMPU9250(){
  delay(200);
  Wire.beginTransmission(0x68); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission(); delay(10); // Wake
  Wire.beginTransmission(0x68); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission(); delay(5); // Gyro ±500
  Wire.beginTransmission(0x68); Wire.write(0x1C); Wire.write(0x08); Wire.endTransmission(); delay(5); // Acc ±4g
  Wire.beginTransmission(0x68); Wire.write(0x37); Wire.write(0x02); Wire.endTransmission(); delay(5); // Bypass
  Serial.println("MPU9250 init OK");
}

void readMPU9250(SensorData* d){
  Wire.beginTransmission(0x68); Wire.write(0x3B);
  if(Wire.endTransmission(false)==0 && Wire.requestFrom(0x68,14,true)==14){
    int16_t ax=Wire.read()<<8 | Wire.read();
    int16_t ay=Wire.read()<<8 | Wire.read();
    int16_t az=Wire.read()<<8 | Wire.read();
    int16_t tt=Wire.read()<<8 | Wire.read();
    int16_t gx=Wire.read()<<8 | Wire.read();
    int16_t gy=Wire.read()<<8 | Wire.read();
    int16_t gz=Wire.read()<<8 | Wire.read();

    float axg=ax/8192.0f, ayg=ay/8192.0f, azg=az/8192.0f;
    float gxd=gx/65.5f,   gyd=gy/65.5f,   gzd=gz/65.5f;

    static float pax=0, pay=0, paz=0, pgx=0, pgy=0, pgz=0;
    d->accelX=lpf(axg,pax); d->accelY=lpf(ayg,pay); d->accelZ=lpf(azg,paz);
    d->gyroX =lpf(gxd,pgx); d->gyroY =lpf(gyd,pgy); d->gyroZ =lpf(gzd,pgz);
    d->temp=tt/340.0f+36.53f;
    pax=d->accelX; pay=d->accelY; paz=d->accelZ; pgx=d->gyroX; pgy=d->gyroY; pgz=d->gyroZ;
  }
}

void initBMP280(){
  Wire.beginTransmission(0x76); Wire.write(0xF4); Wire.write(0x27); Wire.endTransmission();
  Serial.println("BMP280 init (log only)");
}
void readBMP280(SensorData* d){
  Wire.beginTransmission(0x76); Wire.write(0xF7);
  if(Wire.endTransmission(false)==0 && Wire.requestFrom(0x76,6,true)==6){
    uint32_t p = (Wire.read()<<12) | (Wire.read()<<4) | (Wire.read()>>4);
    uint32_t t = (Wire.read()<<12) | (Wire.read()<<4) | (Wire.read()>>4);
    d->pressure = p/256.0f;
    d->temperature = t/5120.0f + 275.15f;
    d->altitude = 44330.0f*(1.0f - pow(d->pressure/101325.0f, 0.1903f));
  }
}

// ==================== GPS (tối giản) ====================
void initGPS(){ GPSSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX); Serial.println("GPS init"); }
void readGPS(SensorData* d){
  if(GPSSerial.available()){ GPSSerial.readStringUntil('\n'); d->gpsValid=true; d->gpsSatellites=8; }
}

// ==================== ATTITUDE từ MPU (complementary) ====================
void updateAttitudeFromMPU(const SensorData* s, float dt){
  float accRoll  = atan2f(s->accelY, s->accelZ) * 57.2958f;
  float accPitch = atan2f(-s->accelX, sqrtf(s->accelY*s->accelY + s->accelZ*s->accelZ)) * 57.2958f;

  float rEst = 0.98f*(attRollDeg  + s->gyroX*dt) + 0.02f*accRoll;
  float pEst = 0.98f*(attPitchDeg + s->gyroY*dt) + 0.02f*accPitch;

  attRollDeg  = ORIENT_ROLL_SIGN  * rEst;
  attPitchDeg = ORIENT_PITCH_SIGN * pEst;
  gyroZ_dps   = ORIENT_YAW_SIGN   * s->gyroZ;
}

// ==================== PID (Yaw only) ====================
void resetPID(PIDData* p){
  p->yawIntegral=0;
  p->yawDerivative=0;
  p->yawPrevError=0;
}
float calculatePID(float sp, float in, float kp,float ki,float kd,
                   float* integ,float* deriv,float* prevErr,float dt){
  float err=sp-in;
  *integ += err*dt;
  *integ = constrainFloat(*integ, -50.0f, 50.0f);
  float d = (err - *prevErr)/max(dt,1e-4f);
  *deriv = d;
  *prevErr = err;
  float out = kp*err + ki*(*integ) + kd*d;
  return constrainFloat(out, -400.0f, 400.0f);
}
void updatePID(PIDData* p, float dt){
  // ----- RC with signs & deadzones -----
  float rIn = RC_ROLL_SIGN  * mapFloat(rcData.roll,  rollMin,  rollMax,  -500, 500);
  if (fabsf(rIn - RC_ROLL_SIGN*rollCenter)  < DEADZONE_PERCENT*500)  rIn = 0;

  float pIn = RC_PITCH_SIGN * mapFloat(rcData.pitch, pitchMin, pitchMax, -500, 500);
  if (fabsf(pIn - RC_PITCH_SIGN*pitchCenter) < DEADZONE_PERCENT*500) pIn = 0;

  float yIn = RC_YAW_SIGN   * mapFloat(rcData.yaw,   yawMin,   yawMax,   -500, 500);
  if (fabsf(yIn - RC_YAW_SIGN*yawCenter)   < YAW_DEADZONE)           yIn = 0;

  // ----- Roll/Pitch: TẮT PID -> chỉ RC-direct ở mixer (không setpoint/outputs) -----

  // ----- Yaw: GIỮ PID RATE HOLD -----
  p->yawSetpoint = (yIn==0) ? 0.0f : mapFloat(yIn, -500, 500, -180.0f, 180.0f);
  p->yawOutput   = calculatePID(p->yawSetpoint, gyroZ_dps, yawKp, yawKi, yawKd,
                                &p->yawIntegral, &p->yawDerivative, &p->yawPrevError, dt);

  static uint32_t lastPIDDbg=0;
  if(millis()-lastPIDDbg>500){
    Serial.printf("[YAW PID] sp:%.1f dps | cur:%.1f dps | out:%.1f | RC yawIn:%d\n",
                  p->yawSetpoint, gyroZ_dps, p->yawOutput, (int)mapFloat(rcData.yaw,yawMin,yawMax,-500,500));
    lastPIDDbg=millis();
  }
}

// ==================== MIXER (RC-direct Roll/Pitch, PID+RC Yaw) ====================
static inline int pidToUs(float pidOut, float scaleUsPer500){ return (int)(pidOut * (scaleUsPer500/500.0f)); }

void updateMotors(MotorOutput* m, const PIDData* p, const RCData* rc){
  if(!droneArmed){
    m->motor1 = m->motor2 = m->motor3 = m->motor4 = ESC_COMMON_MIN_US;
    for(int i=0;i<4;i++) escWriteUS(i, ESC_COMMON_MIN_US);
    return;
  }

  // Throttle 0..1000 -> từ MOTOR_START_US .. ESC_COMMON_MAX_US (dải CHUNG)
  int t = rc->throttle; if(t < 0) t = 0;
  int base = map(t, 0, 1000, MOTOR_START_US, ESC_COMMON_MAX_US);

  // Scales
  const float SCALE_YAW_US_PER_500     = 60.0f; // cho PID yaw
  const float RC_SCALE_ROLL_US_PER_500 = 50.0f;
  const float RC_SCALE_PITCH_US_PER_500= 50.0f;
  const float RC_SCALE_YAW_US_PER_500  = 40.0f;

  // RC-direct (áp sign)
  int rcRoll  = RC_ROLL_SIGN  * rc->roll;
  int rcPitch = RC_PITCH_SIGN * rc->pitch;
  int rcYaw   = RC_YAW_SIGN   * rc->yaw;

  int rollAdj  = pidToUs(rcRoll,  RC_SCALE_ROLL_US_PER_500);   // PID off
  int pitchAdj = pidToUs(rcPitch, RC_SCALE_PITCH_US_PER_500);  // PID off
  int yawAdj   = pidToUs(p->yawOutput, SCALE_YAW_US_PER_500) + pidToUs(rcYaw, RC_SCALE_YAW_US_PER_500);

  // X-config
  int m1 = base - pitchAdj - rollAdj + yawAdj;  // FL
  int m2 = base - pitchAdj + rollAdj - yawAdj;  // FR
  int m3 = base + pitchAdj + rollAdj + yawAdj;  // BR
  int m4 = base + pitchAdj - rollAdj - yawAdj;  // BL

  // Trim + clamp dải CHUNG
  m1 = constrain(m1 + escTrimUs[0], ESC_COMMON_MIN_US, ESC_COMMON_MAX_US);
  m2 = constrain(m2 + escTrimUs[1], ESC_COMMON_MIN_US, ESC_COMMON_MAX_US);
  m3 = constrain(m3 + escTrimUs[2], ESC_COMMON_MIN_US, ESC_COMMON_MAX_US);
  m4 = constrain(m4 + escTrimUs[3], ESC_COMMON_MIN_US, ESC_COMMON_MAX_US);

  m->motor1 = m1; m->motor2 = m2; m->motor3 = m3; m->motor4 = m4;

  escWriteUS(0, m->motor1);
  escWriteUS(1, m->motor2);
  escWriteUS(2, m->motor3);
  escWriteUS(3, m->motor4);

  static uint32_t lastDbg=0;
  if(millis()-lastDbg>250){
    Serial.printf("[MOTOR RC-Direct] base:%d | adj R/P/Y:%d/%d/%d | M1:%d M2:%d M3:%d M4:%d\n",
      base, rollAdj, pitchAdj, yawAdj, m->motor1, m->motor2, m->motor3, m->motor4);
    lastDbg=millis();
  }
}

// ==================== OLED ====================
void updateOLED(){
  if(xSemaphoreTake(displayMutex, pdMS_TO_TICKS(10))==pdTRUE){
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x10_tr);
    u8g2.drawStr(0, 8,  "LgC Drone v2.6-yawOnly");
    char rcStr[24]; sprintf(rcStr,"RC:%s", rcConnected?"ON":"OFF"); u8g2.drawStr(0, 20, rcStr);
    char tStr[24];  sprintf(tStr, "T:%.0f%%", rcData.throttle/10.0f); u8g2.drawStr(0, 32, tStr);
    char rpStr[24]; sprintf(rpStr, "R:%d P:%d", rcData.roll, rcData.pitch); u8g2.drawStr(0, 44, rpStr);
    char yStr[24];  sprintf(yStr, "Y:%d %s", rcData.yaw, droneArmed?"ARM":"DIS"); u8g2.drawStr(0, 56, yStr);
    u8g2.sendBuffer();
    xSemaphoreGive(displayMutex);
  }
}

// ==================== TASKS ====================
void sensorTask(void*){
  TickType_t last = xTaskGetTickCount();
  while(1){
    if(xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(10))==pdTRUE){
      readMPU9250(&sensorData);
      readBMP280(&sensorData);  // log only
      xSemaphoreGive(i2cMutex);
    }
    sensorData.timestamp = xTaskGetTickCount()*portTICK_PERIOD_MS;

    if(xQueueSend(sensorQueue,&sensorData,0)!=pdTRUE){
      xQueueReceive(sensorQueue,&sensorData,0);
      xQueueSend(sensorQueue,&sensorData,0);
    }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(SENSOR_READ_INTERVAL));
  }
}

void pidTask(void*){
  TickType_t last = xTaskGetTickCount();
  SensorData s; uint32_t lastTs=millis();
  while(1){
    if(xQueueReceive(sensorQueue,&s,pdMS_TO_TICKS(5))==pdTRUE){
      uint32_t now=millis(); float dt = (now-lastTs)/1000.0f; if(dt<=0) dt=PID_UPDATE_INTERVAL/1000.0f; lastTs=now;
      updateAttitudeFromMPU(&s, dt);
      if(xSemaphoreTake(pidMutex, pdMS_TO_TICKS(5))==pdTRUE){
        updatePID(&pidData, dt); // chỉ cập nhật yaw PID & lưu RC-sign deadzones
        pidData.timestamp = xTaskGetTickCount()*portTICK_PERIOD_MS;
        xSemaphoreGive(pidMutex);
        if(xQueueSend(pidQueue,&pidData,0)!=pdTRUE){ xQueueReceive(pidQueue,&pidData,0); xQueueSend(pidQueue,&pidData,0); }
      }
    }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(PID_UPDATE_INTERVAL));
  }
}

void motorTask(void*){
  TickType_t last=xTaskGetTickCount(); PIDData p;
  Serial.println("MotorTask started");
  while(1){
    while(xQueueReceive(pidQueue,&p,0)==pdTRUE) { /* keep latest */ }
    updateMotors(&motorOutput, &p, &rcData);
    motorOutput.timestamp = xTaskGetTickCount()*portTICK_PERIOD_MS;

    static uint32_t t=0; if(millis()-t>500){
      Serial.printf("Motor ARM:%s | %d %d %d %d\n", droneArmed?"YES":"NO", motorOutput.motor1, motorOutput.motor2, motorOutput.motor3, motorOutput.motor4);
      t=millis();
    }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(MOTOR_UPDATE_INTERVAL));
  }
}

void gpsTask(void*){
  TickType_t last=xTaskGetTickCount();
  while(1){ readGPS(&sensorData); vTaskDelayUntil(&last, pdMS_TO_TICKS(GPS_READ_INTERVAL)); }
}

void displayTask(void*){
  TickType_t last=xTaskGetTickCount();
  while(1){ updateOLED(); vTaskDelayUntil(&last, pdMS_TO_TICKS(DISPLAY_UPDATE_INTERVAL)); }
}

void rcCheckTask(void*){
  TickType_t last=xTaskGetTickCount();
  while(1){
    if(radio.available()){
      radio.read(&rcData, sizeof(RCData));
      if(validateRCData(&rcData)){
        rcConnected=true; lastRCTime=millis();

        static uint8_t lastBtn1=0; static uint32_t lastToggle=0;
        if(rcData.button1==1 && lastBtn1==0 && (millis()-lastToggle)>300){
          Serial.println("[RC] BTN1 pressed -> toggle ARM");
          if(rcData.throttle>200){ Serial.println("ARM FAIL: Throttle > 200. Hạ hết ga!"); }
          else{
            droneArmed=!droneArmed; lastToggle=millis();
            if(droneArmed){
              rcData.throttle=0;
              digitalWrite(STATUS_LED,HIGH);
              Serial.println("=== ARMED (kick) ===");
              // ARM-kick ngắn tự động để vượt deadband đồng đều
              const int kick = max(MOTOR_START_US, ARM_KICK_US);
              escWriteUS(0, kick); escWriteUS(1, kick); escWriteUS(2, kick); escWriteUS(3, kick);
              vTaskDelay(pdMS_TO_TICKS(ARM_KICK_MS));
              escWriteUS(0, MOTOR_START_US); escWriteUS(1, MOTOR_START_US);
              escWriteUS(2, MOTOR_START_US); escWriteUS(3, MOTOR_START_US);
            }else{
              digitalWrite(STATUS_LED,LOW);
              resetPID(&pidData);
              Serial.println("=== DISARMED ===");
              for(int i=0;i<4;i++) escWriteUS(i, ESC_COMMON_MIN_US);
            }
          }
        }
        lastBtn1=rcData.button1;

        static uint32_t lastDbg=0;
        if(millis()-lastDbg>500){
          Serial.printf("[RC] T:%u R:%d P:%d Y:%d | B1:%d B2:%d B3:%d\n",
            rcData.throttle, rcData.roll, rcData.pitch, rcData.yaw, rcData.button1, rcData.button2, rcData.button3);
          lastDbg=millis();
        }
      }
    }
    if(millis()-lastRCTime>rcTimeout){
      if(rcConnected){ Serial.println("RC TIMEOUT -> DISARM"); }
      rcConnected=false; if(droneArmed){ droneArmed=false; digitalWrite(STATUS_LED,LOW); resetPID(&pidData); }
      for(int i=0;i<4;i++) escWriteUS(i, ESC_COMMON_MIN_US);
    }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(RC_CHECK_INTERVAL));
  }
}

// ==================== SETUP/LOOP ====================
void setup(){
  Serial.begin(115200);
  Serial.println("LgC Drone Firmware v2.6-yawOnly Starting...");
  pinMode(STATUS_LED, OUTPUT); digitalWrite(STATUS_LED, LOW);

  // I2C nhanh cho MPU
  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  delay(200);

  // OLED
  u8g2.begin(); u8g2.clearBuffer(); u8g2.setFont(u8g2_font_6x10_tr);
  u8g2.drawStr(0,32,"Initializing..."); u8g2.sendBuffer();

  // Sensors
  initMPU9250(); delay(80);
  initBMP280();  delay(30);
  initGPS();

  // ESC PWM
  initESCs();

  // NRF24
  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CSN_PIN); delay(50);
  if(!radio.begin()){ Serial.println("NRF24L01 init FAILED (check wiring)"); }
  else{
    radio.setPALevel(POWER_LEVEL);
    radio.setChannel(CHANNEL);
    radio.setPayloadSize(sizeof(RCData));
    radio.setDataRate(DATA_RATE);
    radio.setRetries(1,3);
    radio.setAutoAck(true);
    radio.openReadingPipe(1,(uint8_t*)ADDRESS);
    radio.startListening();
    Serial.println("NRF24L01 RX ready");
  }

  // FreeRTOS objects
  sensorQueue=xQueueCreate(5,sizeof(SensorData));
  pidQueue   =xQueueCreate(5,sizeof(PIDData));
  motorQueue =xQueueCreate(5,sizeof(MotorOutput));
  i2cMutex   =xSemaphoreCreateMutex();
  pidMutex   =xSemaphoreCreateMutex();
  displayMutex=xSemaphoreCreateMutex();
  if(!sensorQueue||!pidQueue||!motorQueue||!i2cMutex||!pidMutex||!displayMutex){
    Serial.println("FreeRTOS object create FAILED"); while(1);
  }

  // Tasks
  xTaskCreatePinnedToCore(sensorTask, "SensorTask", 4096, NULL, 3, &sensorTaskHandle, 0);
  xTaskCreatePinnedToCore(pidTask,    "PIDTask",    4096, NULL, 4, &pidTaskHandle,    1);
  xTaskCreatePinnedToCore(motorTask,  "MotorTask",  4096, NULL, 4, &motorTaskHandle,  1);
  xTaskCreatePinnedToCore(gpsTask,    "GPSTask",    2048, NULL, 2, &gpsTaskHandle,    0);
  xTaskCreatePinnedToCore(displayTask,"DisplayTask",4096, NULL, 1, &displayTaskHandle,0);
  xTaskCreatePinnedToCore(rcCheckTask,"RCCheckTask",2048, NULL, 3, &rcCheckTaskHandle,0);

  Serial.println("All tasks created. === READY ===");
  u8g2.clearBuffer();
  u8g2.drawStr(0, 8,  "LgC Drone v2.6-yawOnly");
  u8g2.drawStr(0, 20, "Ready! BTN1=Arm");
  u8g2.drawStr(0, 32, "Roll/Pitch: RC");
  u8g2.drawStr(0, 44, "Yaw: PID Rate");
  u8g2.drawStr(0, 56, "LEDC 50Hz / NRF");
  u8g2.sendBuffer();
}

void loop(){ vTaskDelete(NULL); }
