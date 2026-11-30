#ifndef SENSOR_PMW3901_H
#define SENSOR_PMW3901_H

#include <Arduino.h>
#include <SPI.h>

class SensorPMW3901 {
private:
    int csPin;
    bool sensorOK; 
    const float SCALE_FACTOR = 0.0042;

public:
   
    bool init(int cPin);
    bool isOK() const { return sensorOK; }

    void update(float altitude, float dt, float &velX, float &velY, float &relX, float &relY);
};

#endif
