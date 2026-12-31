#include <ACB_SmartCar_V2.h>
#include <Bluepad32.h>
#include <algorithm>
#include <cmath>

ACB_SmartCar_V2 ACB_SmartCar;
ControllerPtr xBoxController = nullptr;

void onConnectedController(ControllerPtr ctl) {
  xBoxController = ctl;
}

void onDisconnectedController(ControllerPtr ctl) {
  if (xBoxController == ctl) {
    xBoxController = nullptr;
  }
}

double applyDeadzone(double value, double deadzone = 0.08) {
  return (std::abs(value) < deadzone) ? 0.0 : value;
}

void calculateMecanum(double vy, double vx, double omega, double wheelSpeeds[4]) {
  double frontLeft = vy + vx + omega;
  double frontRight = vy - vx - omega;
  double backLeft = vy - vx + omega;
  double backRight = vy + vx - omega;

  double maxMagnitude = std::max({
    std::abs(frontLeft),
    std::abs(frontRight),
    std::abs(backLeft),
    std::abs(backRight),
    1.0
  });

  wheelSpeeds[0] = frontLeft / maxMagnitude;
  wheelSpeeds[1] = frontRight / maxMagnitude;
  wheelSpeeds[2] = backLeft / maxMagnitude;
  wheelSpeeds[3] = backRight / maxMagnitude;

}


void setup() {
  Serial.begin(115200);
  ACB_SmartCar.Init();
  BP32.setup(&onConnectedController, &onDisconnectedController);
}

void loop() {
  BP32.update();

  if (xBoxController && xBoxController -> isConnected()) {
    double vy = applyDeadzone(-xBoxController->axisY() / 512.0);
    double vx = applyDeadzone(xBoxController->axisX() / 512.0);
    double omega = applyDeadzone(xBoxController->axisRX() / 512.0);

    double wheelSpeeds[4];
    calculateMecanum(vy, vx, omega,wheelSpeeds);
    
    ACB_SmartCar.motorControl(1, (int) (wheelSpeeds[0] * 255));
    ACB_SmartCar.motorControl(2, (int) (wheelSpeeds[2] * 255));
    ACB_SmartCar.motorControl(3, (int) (wheelSpeeds[1]* 255));
    ACB_SmartCar.motorControl(4, (int) (wheelSpeeds[3] * 255));

  } else {
    ACB_SmartCar.Move(Stop, 0);
  }
}

