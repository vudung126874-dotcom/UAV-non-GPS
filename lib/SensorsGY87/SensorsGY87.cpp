#include "SensorsGY87.h"

bool SensorsGY87::init() {
    angleRoll = 0.0;
    anglePitch = 0.0;
    lastTime = millis();
    lastValidAltitude = 0.0;
    gyroBiasX = 0.0f;
    gyroBiasY = 0.0f;
    gyroBiasZ = 0.0f;
    anglesInitialized = false;
    imuConverged = false;

    // Đánh thức MPU6050 (thoát chế độ sleep) — KIỂM TRA kết quả endTransmission().
    // Trả về 0 nghĩa là thành công; khác 0 là lỗi bus I2C (NACK, timeout...).
    Wire.beginTransmission(MPU_addr);
    Wire.write(0x6B);
    Wire.write(0);
    uint8_t wakeResult = Wire.endTransmission(true);
    imuOK = (wakeResult == 0);

    if (!imuOK) {
        Serial.printf("Lỗi: Không đánh thức được MPU6050 (mã lỗi I2C: %d)!\n", wakeResult);
    }

    // BMP180: nếu begin() thất bại, TUYỆT ĐỐI không được gọi bmp.readAltitude()
    // sau này — đó là nguyên nhân gây crash IntegerDivideByZero đã gặp.
    baroOK = bmp.begin();
    if (!baroOK) {
        Serial.println("Lỗi: Không tìm thấy cảm biến BMP180 trên GY-87! "
                        "Độ cao > 4m sẽ KHÔNG khả dụng (chỉ dùng được VL53L1X).");
    }

    return imuOK; // IMU là bắt buộc để bay; baro chỉ là dự phòng cho độ cao lớn
}

bool SensorsGY87::updateIMU(float &outRoll, float &outPitch, float &outRateRoll, float &outRatePitch, float &outRateYaw) {
    if (!imuOK) return false; // Không đọc IMU nếu init thất bại — tránh dữ liệu rác

    unsigned long currentTime = millis();
    float dt = (currentTime - lastTime) / 1000.0;
    if (dt < 0.005) return true; // chưa tới lúc đọc, không tính là lỗi
    lastTime = currentTime;

    Wire.beginTransmission(MPU_addr);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) return false; // lỗi bus, bỏ qua chu kỳ này

    uint8_t received = Wire.requestFrom(MPU_addr, 14, true);
    if (received < 14) return false; // đọc thiếu byte, dữ liệu không tin cậy, bỏ qua

    int16_t AcX_raw = Wire.read() << 8 | Wire.read();
    int16_t AcY_raw = Wire.read() << 8 | Wire.read();
    int16_t AcZ_raw = Wire.read() << 8 | Wire.read();
    Wire.read(); Wire.read(); // Bỏ qua nhiệt độ
    int16_t GyX_raw = Wire.read() << 8 | Wire.read();
    int16_t GyY_raw = Wire.read() << 8 | Wire.read();
    int16_t GyZ_raw = Wire.read() << 8 | Wire.read();

    // ÁP DỤNG DẤU BÙ HƯỚNG LẮP ĐẶT: board GY-87 lắp úp ngược so với chuẩn nên
    // cần đảo dấu các trục tương ứng — xem giải thích và cách xác định đúng
    // dấu ở đầu file SensorsGY87.h (mục CẤU HÌNH HƯỚNG LẮP ĐẶT).
    int16_t AcX = ACCEL_X_SIGN * AcX_raw;
    int16_t AcY = ACCEL_Y_SIGN * AcY_raw;
    int16_t AcZ = ACCEL_Z_SIGN * AcZ_raw;
    // TRỪ BIAS TĨNH TRƯỚC KHI ÁP DẤU: gyroBias* được đo trên trục thô (xem
    // calibrateGyroBias(), đọc cùng thanh ghi 0x43 nên cùng hệ quy chiếu),
    // vậy phải trừ trước rồi mới nhân dấu lắp đặt, nếu không trên trục bị
    // đảo dấu, bias sẽ bị CỘNG thay vì TRỪ, gây trôi ngược chiều.
    float GyX = GYRO_X_SIGN * ((float)GyX_raw - gyroBiasX);
    float GyY = GYRO_Y_SIGN * ((float)GyY_raw - gyroBiasY);
    float GyZ = GYRO_Z_SIGN * ((float)GyZ_raw - gyroBiasZ);

    // Bảo vệ chống chia cho 0 trong atan2/sqrt khi AcY=AcZ=0 (hiếm nhưng có thể
    // xảy ra nếu cảm biến bị lỗi đọc/nhiễu I2C, trả về toàn bộ giá trị 0)
    if (AcY == 0 && AcZ == 0) return false;

    float accelAngleRoll = atan2(AcY, AcZ) * 180 / PI;
    float accelAnglePitch = atan2(-AcX, sqrt((float)AcY * AcY + (float)AcZ * AcZ)) * 180 / PI;

    outRateRoll = GyX / 131.0;
    outRatePitch = GyY / 131.0;
    outRateYaw = GyZ / 131.0;

    // SEED GÓC BAN ĐẦU TỪ ACCEL: lần đọc hợp lệ đầu tiên, gán thẳng
    // angleRoll/anglePitch = góc tính từ accel thay vì để mặc định 0 rồi bò
    // dần lên qua nhiều chu kỳ (trọng số accel chỉ 2%/chu kỳ trong filter bù
    // bên dưới => hội tụ rất chậm). Việc này KHÔNG thay thế primeAngleFilter()
    // — vẫn cần chạy vài chục chu kỳ để rate integration + dt ổn định.
    if (!anglesInitialized) {
        angleRoll = accelAngleRoll;
        anglePitch = accelAnglePitch;
        anglesInitialized = true;
    } else {
        // Bộ lọc bù (complementary filter)
        angleRoll = 0.98 * (angleRoll + outRateRoll * dt) + 0.02 * accelAngleRoll;
        anglePitch = 0.98 * (anglePitch + outRatePitch * dt) + 0.02 * accelAnglePitch;
    }

    outRoll = angleRoll;
    outPitch = anglePitch;
    return true;
}

bool SensorsGY87::calibrateGyroBias(uint16_t samples) {
    if (!imuOK) return false;
    Serial.printf("[IMU] Hiệu chuẩn gyro bias (%u mẫu) — GIỮ DRONE NẰM YÊN TUYỆT ĐỐI...\n", samples);

    long sumX = 0, sumY = 0, sumZ = 0;
    uint16_t validCount = 0;

    for (uint16_t i = 0; i < samples; i++) {
        // Đọc thẳng thanh ghi GYRO_XOUT_H (0x43), bỏ qua accel/nhiệt độ —
        // nhanh hơn đọc cả block 0x3B, và đây là dữ liệu THÔ, TRƯỚC khi áp
        // dấu lắp đặt (khớp với cách updateIMU() trừ bias, xem ở trên).
        Wire.beginTransmission(MPU_addr);
        Wire.write(0x43);
        if (Wire.endTransmission(false) != 0) { delay(2); continue; }
        uint8_t received = Wire.requestFrom(MPU_addr, 6, true);
        if (received < 6) { delay(2); continue; }

        int16_t gx = Wire.read() << 8 | Wire.read();
        int16_t gy = Wire.read() << 8 | Wire.read();
        int16_t gz = Wire.read() << 8 | Wire.read();

        sumX += gx; sumY += gy; sumZ += gz;
        validCount++;
        delay(2); // dàn đều lấy mẫu, tránh dồn dập gây timeout I2C
    }

    // Nếu quá nửa số mẫu lỗi, bias tính ra không đáng tin — KHÔNG nên cho
    // ARM trong trường hợp này (main.cpp sẽ dùng giá trị trả về để quyết định).
    if (validCount < samples / 2) {
        Serial.println("[IMU] Hiệu chuẩn gyro THẤT BẠI: quá nhiều lỗi I2C khi lấy mẫu.");
        return false;
    }

    gyroBiasX = (float)sumX / validCount;
    gyroBiasY = (float)sumY / validCount;
    gyroBiasZ = (float)sumZ / validCount;

    Serial.printf("[IMU] Gyro bias đo được: X=%.1f Y=%.1f Z=%.1f (LSB thô, %u/%u mẫu hợp lệ)\n",
                  gyroBiasX, gyroBiasY, gyroBiasZ, validCount, samples);
    return true;
}

void SensorsGY87::primeAngleFilter(uint16_t cycles) {
    if (!imuOK) return;
    Serial.printf("[IMU] Đang hội tụ bộ lọc góc (%u chu kỳ)...\n", cycles);

    float r, p, rr, rp, ry;
    lastTime = millis(); // reset mốc dt — tránh dt "khủng" cộng dồn từ thời gian calibrateGyroBias() vừa chạy
    for (uint16_t i = 0; i < cycles; i++) {
        updateIMU(r, p, rr, rp, ry);
        delay(5); // ~200Hz, đủ nhanh để hội tụ mà không dồn bus I2C
    }
    imuConverged = true;
    Serial.printf("[IMU] Hội tụ xong. Roll=%.2f° Pitch=%.2f°\n", angleRoll, anglePitch);
}

float SensorsGY87::getBarometricAltitude() {
    // SỬA LỖI CHÍNH: không gọi bmp.readAltitude() nếu init thất bại.
    // Trả về giá trị cuối cùng còn hợp lệ (mặc định 0 nếu chưa từng đọc được).
    if (!baroOK) {
        return lastValidAltitude;
    }
    lastValidAltitude = bmp.readAltitude(101325.0);
    return lastValidAltitude;
}
