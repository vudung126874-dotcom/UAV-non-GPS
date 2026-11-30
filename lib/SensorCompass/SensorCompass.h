#ifndef SENSOR_COMPASS_H
#define SENSOR_COMPASS_H

#include <Arduino.h>
#include <Wire.h>

enum CompassChipType {
    COMPASS_NONE = 0,
    COMPASS_HMC5883L,
    COMPASS_QMC5883L,
    COMPASS_QMC5883P 
};

class SensorCompass {
private:
    CompassChipType chipType;
    bool sensorOK;
    float offsetX, offsetY, offsetZ;

    bool detectHMC5883L();
    bool detectQMC5883L();
    bool detectQMC5883P();
    void readRawHMC5883L(int16_t &mx, int16_t &my, int16_t &mz, bool &readOK);
    void readRawQMC5883L(int16_t &mx, int16_t &my, int16_t &mz, bool &readOK);
    void readRawQMC5883P(int16_t &mx, int16_t &my, int16_t &mz, bool &readOK);

    // Circuit breaker: nếu đọc lỗi liên tiếp quá nhiều lần (chip bị rớt kết
    // nối, hoặc bị dò nhầm lúc init do bus thả nổi), TỰ ĐỘNG tắt cảm biến
    // thay vì tiếp tục spam lỗi I2C mỗi vòng lặp vô thời hạn.
    int consecutiveFailures;
    static const int MAX_CONSECUTIVE_FAILURES = 10;

public:
    SensorCompass();

    // Tự động dò chip: thử HMC5883L (địa chỉ 0x1E) trước, sau đó QMC5883L
    // (địa chỉ 0x0D). Trả về true nếu tìm thấy 1 trong 2, false nếu cả hai
    // đều không phản hồi (VD board không có la bàn, hoặc lỗi hàn/dây).
    bool init();

    bool isOK() const { return sensorOK; }
    CompassChipType getChipType() const { return chipType; }
    int getConsecutiveFailures() const { return consecutiveFailures; }

    void setCalibrationOffset(float ox, float oy, float oz);
    void getCalibrationOffset(float &ox, float &oy, float &oz) const { ox = offsetX; oy = offsetY; oz = offsetZ; }

    // Đọc dữ liệu từ trường THÔ (chưa trừ offset) — dùng cho quy trình hiệu
    // chỉnh (xoay 360° ghi min/max). Trả về false nếu đọc lỗi.
    bool getRawMagnetometer(int16_t &mx, int16_t &my, int16_t &mz);

    // Trả về góc yaw đã bù nghiêng (tilt-compensated), đơn vị độ, khoảng 0-360.
    // rollDeg, pitchDeg lấy từ GY-87 (IMU) để bù sai số khi drone không nằm ngang.
    float getHeadingDegrees(float rollDeg, float pitchDeg);
};

#endif
