# Test
Arduino Code for Arduino Nano ESP32 to control an FPV drone autonomously.

// NOTE on FlightController.h:

// MOTOR.h must currently be included before IMU.h.
// On the Arduino Nano ESP32 this avoids an initialization conflict
// between ESP32Servo and the IMU libraries.
// If the architecture is refactored later, revisit this dependency.
