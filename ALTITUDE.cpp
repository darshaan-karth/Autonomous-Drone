#include "ALTITUDE.h"

bool ALTITUDE::begin() {
  if(!_bmp.begin(0x76)){
    return false;
  }

  _bmp.setSampling(
    Adafruit_BMP280::MODE_NORMAL,
    Adafruit_BMP280::SAMPLING_X2,
    Adafruit_BMP280::SAMPLING_X16,
    Adafruit_BMP280::FILTER_X16,
    Adafruit_BMP280::STANDBY_MS_1
  );

  float sum = 0;

  for(int i = 0; i < 100; i++) {
    sum += _bmp.readAltitude(_seaLevelPressure);
    delay(10);
  }

  _groundAltitude = sum/100.0f;

  return true;
}

float ALTITUDE::getAbsoluteAlt() {
  return _bmp.readAltitude(_seaLevelPressure);
}

float ALTITUDE::getRelativeAlt() {
  return (_bmp.readAltitude(_seaLevelPressure) - _groundAltitude);
}

float ALTITUDE::getPressure() {
  return _bmp.readPressure();
}

float ALTITUDE::getTemperature() {
  return _bmp.readTemperature();
}