# LgC Drone Project - ESP32 Quadcopter với RC Controller

## Tổng quan
Dự án drone quadcopter sử dụng ESP32 với hệ thống điều khiển từ xa qua NRF24L01. Drone được thiết kế với kiến trúc FreeRTOS đa luồng, hỗ trợ điều khiển RC trực tiếp cho Roll/Pitch và PID rate hold cho Yaw.

## Cấu trúc dự án
```
drone/
├── RC_Final.ino          # Transmitter (Remote Controller)
├── Drone_Final.ino       # Receiver (Drone Firmware)
└── README.md             # Tài liệu này
```

## Thông số kỹ thuật

### Hardware
- **MCU**: ESP32 (Dual Core)
- **Radio**: NRF24L01 (2.4GHz)
- **Sensors**: 
  - MPU9250 (Accelerometer + Gyroscope + Magnetometer)
  - BMP280 (Barometric Pressure)
  - GPS NEO-6M (Tùy chọn)
- **Display**: OLED SH1106 128x64
- **ESC**: 4x ESC với PWM 50Hz
- **Motors**: 4x Brushless DC Motor (X-config)

### Software
- **Framework**: Arduino IDE + ESP32
- **OS**: FreeRTOS (Multi-threading)
- **Radio Protocol**: Custom RCData packet
- **Control**: RC-direct (Roll/Pitch) + PID Rate Hold (Yaw)

## Sơ đồ kết nối

### RC Controller (RC_Final.ino)
```
ESP32 Pinout:
- NRF24L01: CE=4, CSN=5, SCK=18, MOSI=23, MISO=19
- Joystick: LX=35, LY=34, RX=32, RY=33
- Buttons: B1=21, B2=22, B3=25
- LED: 2
```

### Drone (Drone_Final.ino)
```
ESP32 Pinout:
- NRF24L01: CE=4, CSN=5, SCK=14, MOSI=23, MISO=27
- GPS: RX=16, TX=17 (UART2)
- I2C: SDA=21, SCL=22 (MPU9250 + OLED + BMP280)
- ESC PWM: 
  - M1 (FL-CCW): GPIO18
  - M2 (FR-CW):  GPIO19  
  - M3 (BR-CCW): GPIO25
  - M4 (BL-CW):  GPIO26
- Status LED: GPIO2
```

## Tính năng chính

### RC Controller
- **4 kênh điều khiển**: Throttle, Roll, Pitch, Yaw
- **3 nút bấm**: Button1 (ARM/DISARM), Button2, Button3
- **Calibration**: Tự động calib joystick khi khởi động
- **Deadzone**: 10% deadzone cho joystick
- **Tần số**: 100Hz transmission
- **Checksum**: Bảo vệ dữ liệu truyền

### Drone Firmware
- **Multi-threading**: 6 tasks chạy song song
- **Sensor fusion**: Complementary filter cho attitude
- **Control modes**:
  - Roll/Pitch: RC-direct (không PID)
  - Yaw: PID rate hold từ gyroZ
- **Safety features**:
  - Auto disarm khi mất tín hiệu
  - Throttle cut-off khi ARM
  - ESC common range enforcement
- **Display**: OLED hiển thị trạng thái real-time

## Cách sử dụng

### 1. Cài đặt
1. Upload `RC_Final.ino` vào ESP32 làm transmitter
2. Upload `Drone_Final.ino` vào ESP32 làm receiver
3. Kết nối hardware theo sơ đồ pinout

### 2. Calibration
- **RC Controller**: Giữ Button3 khi khởi động để calib joystick (10 giây)
- **Drone**: Tự động calib sensors khi khởi động

### 3. Điều khiển
- **ARM/DISARM**: Button1 (throttle phải < 200)
- **Throttle**: Left joystick Y (0-1000)
- **Roll**: Right joystick X (-500 đến +500)
- **Pitch**: Right joystick Y (-500 đến +500)
- **Yaw**: Left joystick X (-500 đến +500)

### 4. LED Status
- **RC Controller**: Nhấp nháy = có kết nối
- **Drone**: Sáng = ARMED, Tắt = DISARMED

## Cấu hình PID

### Yaw PID (hiện tại)
```cpp
#define PID_YAW_KP   3.0f
#define PID_YAW_KI   0.12f  
#define PID_YAW_KD   0.80f
```

### ESC Configuration
```cpp
#define ESC_COMMON_MIN_US  1000   // Minimum pulse width
#define ESC_COMMON_MAX_US  2000   // Maximum pulse width
#define MOTOR_START_US      1150   // ARM threshold
#define ARM_KICK_US         1250   // ARM kick pulse
```

## Radio Protocol

### RCData Structure
```cpp
struct RCData {
  uint16_t throttle;   // 0..1000
  int16_t  roll;       // -500..500
  int16_t  pitch;      // -500..500
  int16_t  yaw;        // -500..500
  uint8_t  button1;    // 0/1
  uint8_t  button2;    // 0/1
  uint8_t  button3;    // 0/1
  uint32_t timestamp;  // ms
  uint16_t checksum;   // validation
};
```

### Radio Settings
- **Channel**: 76
- **Address**: "RC001"
- **Power**: RF24_PA_MAX
- **Data Rate**: RF24_250KBPS
- **Payload Size**: 16 bytes

## FreeRTOS Tasks

### RC Controller
- `inputTask`: Đọc joystick/buttons (100Hz)
- `sendTask`: Gửi RC data (100Hz)
- `ledTask`: Cập nhật LED status (5Hz)
- `debugTask`: Serial debug (2Hz)

### Drone
- `sensorTask`: Đọc sensors (200Hz)
- `pidTask`: PID calculations (200Hz)
- `motorTask`: ESC control (200Hz)
- `gpsTask`: GPS reading (10Hz)
- `displayTask`: OLED update (10Hz)
- `rcCheckTask`: RC reception (100Hz)

## Troubleshooting

### Vấn đề thường gặp
1. **NRF24L01 không kết nối**
   - Kiểm tra wiring và power supply
   - Đảm bảo channel và address giống nhau
   - Kiểm tra antenna

2. **Drone không ổn định**
   - Calib lại joystick
   - Điều chỉnh PID gains
   - Kiểm tra motor direction

3. **ESC không phản hồi**
   - Kiểm tra PWM frequency (50Hz)
   - Đảm bảo pulse width trong range
   - Calib ESC nếu cần

### Debug Commands
- Serial monitor hiển thị debug info
- OLED hiển thị trạng thái real-time
- LED status cho connection state

## Phát triển

### Thêm tính năng
- GPS hold mode
- Altitude hold với barometer
- Return to home
- Flight modes (Acro, Angle, Horizon)
- OSD overlay

### Tối ưu hóa
- Reduce task frequencies
- Optimize memory usage
- Improve sensor filtering
- Add failsafe modes

## License
Dự án này được phát triển cho mục đích giáo dục và nghiên cứu.

## Tác giả
LgC Drone Project - ESP32 Quadcopter với RC Controller

---
*Lưu ý: Đảm bảo tuân thủ các quy định về bay drone tại địa phương và bay trong khu vực an toàn.*
