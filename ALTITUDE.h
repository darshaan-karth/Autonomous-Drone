#ifndef ALTITUDE_H
#define ALTITUDE_H

#include <Arduino.h>
#include <Adafruit_BMP280.h>

class ALTITUDE {
  private:
    Adafruit_BMP280 _bmp;
    float _groundAltitude = 0.0f;
    float _seaLevelPressure = 1013.25f;

  public:
    bool begin();

    float getAbsoluteAlt();
    float getRelativeAlt();
    float getPressure();
    float getTemperature();
};

#endif