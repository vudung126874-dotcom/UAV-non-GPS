#include "SensorPMW3901.h"

#define REG_PRODUCT_ID     0x00
#define REG_REVISION_ID    0x01
#define REG_MOTION         0x02
#define REG_DELTA_X_L      0x03
#define REG_DELTA_X_H      0x04
#define REG_DELTA_Y_L      0x05
#define REG_DELTA_Y_H      0x06

#define EXPECTED_PRODUCT_ID 0x49 // Theo datasheet PMW3901MB

// PMW3901 yêu cầu SPI Mode 3, tối đa 2MHz (dùng 1MHz cho an toàn/dây dài)
static SPISettings pmwSpiSettings(1000000, MSBFIRST, SPI_MODE3);

static uint8_t readRegister(int csPin, uint8_t reg) {
    digitalWrite(csPin, LOW);
    SPI.transfer(reg & 0x7F); // bit 7 = 0 nghĩa là đọc
    delayMicroseconds(100);   // tSRAD
    uint8_t value = SPI.transfer(0x00);
    digitalWrite(csPin, HIGH);
    delayMicroseconds(20);    // tSCLK-NCS (nghỉ giữa 2 giao dịch)
    return value;
}

bool SensorPMW3901::init(int cPin) {
    csPin = cPin;
    sensorOK = false;
    pinMode(csPin, OUTPUT);
    digitalWrite(csPin, HIGH);

    SPI.begin(18, 19, 23);

    delay(50); 

    SPI.beginTransaction(pmwSpiSettings);
    uint8_t productId = readRegister(csPin, REG_PRODUCT_ID);
    SPI.endTransaction();

    if (productId != EXPECTED_PRODUCT_ID) {
        Serial.printf("Lỗi: Không tìm thấy cảm biến PMW3901! "
                      "(Product ID đọc được: 0x%02X, mong đợi: 0x%02X)\n",
                      productId, EXPECTED_PRODUCT_ID);
        sensorOK = false;
        return false;
    }

    Serial.println("PMW3901: đã xác minh Product ID thành công.");
    sensorOK = true;
    return true;
}

void SensorPMW3901::update(float altitude, float dt, float &velX, float &velY, float &relX, float &relY) {
    velX = 0.0f;
    velY = 0.0f;

    if (!sensorOK || dt <= 0) return; 

    SPI.beginTransaction(pmwSpiSettings);

    uint8_t motion = readRegister(csPin, REG_MOTION);

    int16_t deltaX = 0;
    int16_t deltaY = 0;

    if (motion & 0x80) {
        uint8_t dX_L = readRegister(csPin, REG_DELTA_X_L);
        uint8_t dX_H = readRegister(csPin, REG_DELTA_X_H);
        uint8_t dY_L = readRegister(csPin, REG_DELTA_Y_L);
        uint8_t dY_H = readRegister(csPin, REG_DELTA_Y_H);

        deltaX = (dX_H << 8) | dX_L;
        deltaY = (dY_H << 8) | dY_L;
    }

    SPI.endTransaction();

    if (altitude <= 0) return;

    float distanceX = (float)deltaX * altitude * SCALE_FACTOR;
    float distanceY = (float)deltaY * altitude * SCALE_FACTOR;

    velX = distanceX / dt;
    velY = distanceY / dt;

    relX += distanceX;
    relY += distanceY;
}
