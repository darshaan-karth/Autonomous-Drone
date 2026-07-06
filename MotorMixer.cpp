#include "MotorMixer.h"

MotorOutput MotorMixer::calculate(const Setpoint& setpoint, const ControlOutput& controlOutput) {
  MotorOutput output;

  float throttle = static_cast<float>(setpoint.throttle);
  float roll = controlOutput.roll;
  float pitch = controlOutput.pitch;
  float yaw = controlOutput.yaw;

  //Motor Mixing
  output.frontLeft = throttle - pitch + roll - yaw;
  output.frontRight = throttle - pitch - roll + yaw;

  output.backLeft = throttle + pitch + roll + yaw;
  output.backRight = throttle + pitch - roll - yaw;

  //Clamping Motor Mixed Values
  output.frontLeft = constrain(output.frontLeft, 1000.0f, 1200.0f);
  output.frontRight = constrain(output.frontRight, 1000.0f, 1200.0f);
  output.backLeft = constrain(output.backLeft, 1000.0f, 1200.0f);
  output.backRight = constrain(output.backRight, 1000.0f, 1200.0f);

  return output;
}