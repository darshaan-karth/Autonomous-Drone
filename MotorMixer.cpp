#include "MotorMixer.h"

MotorOutput MotorMixer::calculate(const Setpoint& setpoint, const ControlOutput& controlOutput) {
  MotorOutput output;

  float throttle = static_cast<float>(setpoint.throttle);
  float roll = controlOutput.roll;
  float pitch = controlOutput.pitch;
  float yaw = controlOutput.yaw;

  //Motor Mixing
  output.frontLeft = throttle - pitch + roll + yaw;
  output.frontRight = throttle - pitch - roll - yaw;

  output.backLeft = throttle + pitch + roll - yaw;
  output.backRight = throttle + pitch - roll + yaw;

  //Clamping Motor Mixed Values
  output.frontLeft = constrain(output.frontLeft, _lowPulse, _highPulse);
  output.frontRight = constrain(output.frontRight, _lowPulse, _highPulse);
  output.backLeft = constrain(output.backLeft, _lowPulse, _highPulse);
  output.backRight = constrain(output.backRight, _lowPulse, _highPulse);

  return output;
}