#include "SensorVL53L1X.h"

bool SensorVL53L1X_Module::init() {
    sensor.setTimeout(500);
    if (!sensor.init()) {
        Serial.println("Lỗi: Không tìm thấy cảm biến VL53L1X!");
        return false;
    }
    sensor.setDistanceMode(VL53L1X::Long);
    sensor.setMeasurementTimingBudget(50000);
    sensor.startContinuous(50);
    return true;
}

float SensorVL53L1X_Module::getDistanceMeters() {
    uint16_t dist_mm = sensor.read();
    if (sensor.timeoutOccurred()) {
        return -1.0; // Trả về lỗi nếu timeout
    }
    return (float)dist_mm / 1000.0; // Đổi mm sang mét
}