#include "SensorCompass.h"

// ---- Địa chỉ I2C ----
#define ADDR_HMC5883L 0x1E
#define ADDR_QMC5883L 0x0D
#define ADDR_QMC5883P 0x2C

// ---- Thanh ghi HMC5883L ----
#define HMC_REG_CONFIG_A 0x00
#define HMC_REG_CONFIG_B 0x01
#define HMC_REG_MODE     0x02
#define HMC_REG_DATA_X_MSB 0x03
#define HMC_REG_ID_A     0x0A 
#define HMC_REG_ID_B     0x0B 
#define HMC_REG_ID_C     0x0C

// ---- Thanh ghi QMC5883L ----
#define QMC_REG_DATA_X_LSB 0x00
#define QMC_REG_STATUS     0x06
#define QMC_REG_SET_RESET  0x0B
#define QMC_REG_CONTROL_1  0x09
#define QMC_REG_CHIP_ID    0x0D 


#define QMCP_REG_X_LSB   0x01
#define QMCP_REG_STATUS  0x09
#define QMCP_REG_MODE    0x0A
#define QMCP_REG_CONFIG  0x0B

static bool i2cReadByte(uint8_t addr, uint8_t reg, uint8_t &value) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    uint8_t received = Wire.requestFrom((int)addr, 1, true);
    if (received < 1) return false;
    value = Wire.read();
    return true;
}

static void i2cWriteByte(uint8_t addr, uint8_t reg, uint8_t value) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission(true);
}

SensorCompass::SensorCompass()
    : chipType(COMPASS_NONE), sensorOK(false), offsetX(0), offsetY(0), offsetZ(0),
      consecutiveFailures(0) {}

void SensorCompass::setCalibrationOffset(float ox, float oy, float oz) {
    offsetX = ox;
    offsetY = oy;
    offsetZ = oz;
}

bool SensorCompass::detectHMC5883L() {
    uint8_t a, b, c;
    bool okA = i2cReadByte(ADDR_HMC5883L, HMC_REG_ID_A, a);
    bool okB = i2cReadByte(ADDR_HMC5883L, HMC_REG_ID_B, b);
    bool okC = i2cReadByte(ADDR_HMC5883L, HMC_REG_ID_C, c);
    if (okA && okB && okC && a == 0x48 && b == 0x34 && c == 0x33) {
        // Cấu hình: 8-average, 15Hz, đo bình thường; gain mặc định; chế độ liên tục
        i2cWriteByte(ADDR_HMC5883L, HMC_REG_CONFIG_A, 0x70);
        i2cWriteByte(ADDR_HMC5883L, HMC_REG_CONFIG_B, 0x20);
        i2cWriteByte(ADDR_HMC5883L, HMC_REG_MODE, 0x00);
        return true;
    }
    return false;
}

bool SensorCompass::detectQMC5883L() {
    uint8_t id;
    bool ok = i2cReadByte(ADDR_QMC5883L, QMC_REG_CHIP_ID, id);
    if (ok && id == 0xFF) {
        i2cWriteByte(ADDR_QMC5883L, QMC_REG_SET_RESET, 0x01);
        // Continuous mode, ODR 200Hz, full scale 8G, oversample 512
        i2cWriteByte(ADDR_QMC5883L, QMC_REG_CONTROL_1, 0x1D);
        return true;
    }
    return false;
}

bool SensorCompass::detectQMC5883P() {
    
    Wire.beginTransmission(ADDR_QMC5883P);
    uint8_t ackResult = Wire.endTransmission();
    if (ackResult != 0) return false;

   
    i2cWriteByte(ADDR_QMC5883P, QMCP_REG_MODE, 0xCF);
    delay(3);
    i2cWriteByte(ADDR_QMC5883P, QMCP_REG_CONFIG, 0x08);
    delay(3);
    return true;
}

bool SensorCompass::init() {
    sensorOK = false;
    chipType = COMPASS_NONE;

    if (detectHMC5883L()) {
        chipType = COMPASS_HMC5883L;
        sensorOK = true;
        Serial.println("Compass: đã tìm thấy chip HMC5883L.");
        return true;
    }

    if (detectQMC5883L()) {
        chipType = COMPASS_QMC5883L;
        sensorOK = true;
        Serial.println("Compass: đã tìm thấy chip QMC5883L.");
        return true;
    }

    if (detectQMC5883P()) {
        chipType = COMPASS_QMC5883P;
        sensorOK = true;
        Serial.println("Compass: đã tìm thấy chip QMC5883P (địa chỉ 0x2C).");
        return true;
    }

    Serial.println("Cảnh báo: Không tìm thấy la bàn (đã thử HMC5883L, QMC5883L, QMC5883P). "
                    "Yaw sẽ chạy ở chế độ dự phòng (chỉ giảm xoay, không giữ hướng).");
    return false;
}

void SensorCompass::readRawHMC5883L(int16_t &mx, int16_t &my, int16_t &mz, bool &readOK) {
    Wire.beginTransmission(ADDR_HMC5883L);
    Wire.write(HMC_REG_DATA_X_MSB);
    if (Wire.endTransmission(false) != 0) { mx = my = mz = 0; readOK = false; return; }
    uint8_t received = Wire.requestFrom(ADDR_HMC5883L, 6, true);
    if (received < 6) { mx = my = mz = 0; readOK = false; return; }
    mx = (Wire.read() << 8) | Wire.read();
    mz = (Wire.read() << 8) | Wire.read();
    my = (Wire.read() << 8) | Wire.read();
    readOK = true;
}

void SensorCompass::readRawQMC5883L(int16_t &mx, int16_t &my, int16_t &mz, bool &readOK) {
    Wire.beginTransmission(ADDR_QMC5883L);
    Wire.write(QMC_REG_DATA_X_LSB);
    if (Wire.endTransmission(false) != 0) { mx = my = mz = 0; readOK = false; return; }
    uint8_t received = Wire.requestFrom(ADDR_QMC5883L, 6, true);
    if (received < 6) { mx = my = mz = 0; readOK = false; return; }
    // QMC5883L: LSB trước, thứ tự X, Y, Z
    mx = (Wire.read()) | (Wire.read() << 8);
    my = (Wire.read()) | (Wire.read() << 8);
    mz = (Wire.read()) | (Wire.read() << 8);
    readOK = true;
}

void SensorCompass::readRawQMC5883P(int16_t &mx, int16_t &my, int16_t &mz, bool &readOK) {
    Wire.beginTransmission(ADDR_QMC5883P);
    Wire.write(QMCP_REG_X_LSB);
    if (Wire.endTransmission(false) != 0) { mx = my = mz = 0; readOK = false; return; }
    uint8_t received = Wire.requestFrom(ADDR_QMC5883P, 6, true);
    if (received < 6) { mx = my = mz = 0; readOK = false; return; }
    mx = (Wire.read()) | (Wire.read() << 8);
    my = (Wire.read()) | (Wire.read() << 8);
    mz = (Wire.read()) | (Wire.read() << 8);
    readOK = true;
}

bool SensorCompass::getRawMagnetometer(int16_t &mx, int16_t &my, int16_t &mz) {
    if (!sensorOK) return false;
    bool readOK = false;
    if (chipType == COMPASS_HMC5883L) {
        readRawHMC5883L(mx, my, mz, readOK);
    } else if (chipType == COMPASS_QMC5883L) {
        readRawQMC5883L(mx, my, mz, readOK);
    } else if (chipType == COMPASS_QMC5883P) {
        readRawQMC5883P(mx, my, mz, readOK);
    }
    return readOK;
}

float SensorCompass::getHeadingDegrees(float rollDeg, float pitchDeg) {
    if (!sensorOK) return 0.0f;

    int16_t rawX = 0, rawY = 0, rawZ = 0;
    bool readOK = false;

    if (chipType == COMPASS_HMC5883L) {
        readRawHMC5883L(rawX, rawY, rawZ, readOK);
    } else if (chipType == COMPASS_QMC5883L) {
        readRawQMC5883L(rawX, rawY, rawZ, readOK);
    } else if (chipType == COMPASS_QMC5883P) {
        readRawQMC5883P(rawX, rawY, rawZ, readOK);
    }

    if (!readOK) {
        consecutiveFailures++;
        if (consecutiveFailures >= MAX_CONSECUTIVE_FAILURES) {
            sensorOK = false;
            Serial.println("[COMPASS] Mất kết nối la bàn liên tiếp -> tự động TẮT "
                            "để tránh treo bus I2C. Yaw chuyển về chế độ dự phòng.");
        }
        return 0.0f;
    }
    consecutiveFailures = 0;

    float mx = (float)rawX - offsetX;
    float my = (float)rawY - offsetY;
    float mz = (float)rawZ - offsetZ;

    float rollRad = rollDeg * PI / 180.0f;
    float pitchRad = pitchDeg * PI / 180.0f;

    float xh = mx * cos(pitchRad) + mz * sin(pitchRad);
    float yh = mx * sin(rollRad) * sin(pitchRad) + my * cos(rollRad)
             - mz * sin(rollRad) * cos(pitchRad);

    float headingRad = atan2(yh, xh);
    float headingDeg = headingRad * 180.0f / PI;
    if (headingDeg < 0) headingDeg += 360.0f;

    return headingDeg;
}
