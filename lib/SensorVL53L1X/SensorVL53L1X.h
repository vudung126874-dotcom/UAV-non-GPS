#ifndef SENSOR_VL53L1X_H
#define SENSOR_VL53L1X_H

#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>

class SensorVL53L1X_Module {
private:
    VL53L1X sensor;

public:
    bool init();
    float getDistanceMeters(); 
};

#endif