#ifndef SENSORS_GY87_H
#define SENSORS_GY87_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BMP085.h>

// ==================== CẤU HÌNH HƯỚNG LẮP ĐẶT (MOUNTING ORIENTATION) ====================
// Nếu board GY-87 lắp KHÔNG THEO chiều chuẩn (VD úp ngược, xoay 90°...), dữ liệu
// accelerometer/gyro cần đảo dấu hoặc hoán đổi trục tương ứng để bù lại.
// Board "úp ngược" thường là lật 180° quanh TRỤC X hoặc TRỤC Y (không phải quay
// quanh trục Z/yaw) — cụ thể trục nào bị đảo dấu phụ thuộc vào lật quanh trục nào:
//   - Lật quanh trục X (cạnh trái-phải là trục lật): Y và Z đảo dấu, X giữ nguyên.
//   - Lật quanh trục Y (cạnh trước-sau là trục lật): X và Z đảo dấu, Y giữ nguyên.
// MẶC ĐỊNH dưới đây giả sử lật quanh trục X (trường hợp phổ biến nhất khi "úp
// ngược" một board dán phẳng) — NẾU SAI, xem quy trình kiểm tra trong SKILL/README
// (hoặc hỏi lại) để xác định đúng, rồi đổi giá trị bên dưới thành 1 hoặc -1 cho khớp.
#define ACCEL_X_SIGN  1
#define ACCEL_Y_SIGN  (-1)
#define ACCEL_Z_SIGN  (-1)
#define GYRO_X_SIGN   1
#define GYRO_Y_SIGN   (-1)
#define GYRO_Z_SIGN   (-1)

class SensorsGY87 {
private:
    const int MPU_addr = 0x68;
    float angleRoll, anglePitch;
    unsigned long lastTime;
    Adafruit_BMP085 bmp;

    
    bool imuOK;
    bool baroOK;
    float lastValidAltitude; 

    
    float gyroBiasX, gyroBiasY, gyroBiasZ;
    bool anglesInitialized; 
    bool imuConverged;      

public:
  
    bool init();

    bool isImuOK() const { return imuOK; }
    bool isBaroOK() const { return baroOK; }

    
    bool updateIMU(float &outRoll, float &outPitch, float &outRateRoll, float &outRatePitch, float &outRateYaw);
    float getBarometricAltitude();

    
    bool calibrateGyroBias(uint16_t samples = 500);

   
    void primeAngleFilter(uint16_t cycles = 100);

    bool isConverged() const { return imuConverged; }
};

#endif
