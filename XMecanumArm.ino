#include <ACB_SmartCar_V2.h>
#include <Bluepad32.h>
#include <algorithm>
#include <cmath>
#include <ESP32Servo.h>

ACB_SmartCar_V2 ACB_SmartCar;
ControllerPtr xBoxController = nullptr;
Servo armBaseRotation;
Servo stageOne;
Servo stageTwo;
Servo wrist;
Servo claw;

int baseRotationAngle = 90;
int stageOneAngle = 90;
int stageTwoAngle = 90;
int wristAngle = 90;
int clawValue = 0;
int sweepSpeed = 2;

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

  double maxMagnitude = std::max({ std::abs(frontLeft),
                                   std::abs(frontRight),
                                   std::abs(backLeft),
                                   std::abs(backRight),
                                   1.0 });

  wheelSpeeds[0] = frontLeft / maxMagnitude;
  wheelSpeeds[1] = frontRight / maxMagnitude;
  wheelSpeeds[2] = backLeft / maxMagnitude;
  wheelSpeeds[3] = backRight / maxMagnitude;
}


void setup() {
  Serial.begin(115200);
  ACB_SmartCar.Init();

  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  armBaseRotation.attach(25);
  stageOne.attach(26);
  stageTwo.attach(27);
  wrist.attach(33);
  claw.attach(4);

  BP32.setup(&onConnectedController, &onDisconnectedController);
}

void loop() {
  BP32.update();

  if (xBoxController && xBoxController->isConnected()) {
    double vy = applyDeadzone(-xBoxController->axisY() / 512.0);
    double vx = applyDeadzone(xBoxController->axisX() / 512.0);
    double omega = applyDeadzone(xBoxController->axisRX() / 512.0);

    double wheelSpeeds[4];
    calculateMecanum(vy, vx, omega, wheelSpeeds);

    ACB_SmartCar.motorControl(1, (int)(wheelSpeeds[0] * 255));
    ACB_SmartCar.motorControl(2, (int)(wheelSpeeds[2] * 255));
    ACB_SmartCar.motorControl(3, (int)(wheelSpeeds[1] * 255));
    ACB_SmartCar.motorControl(4, (int)(wheelSpeeds[3] * 255));

    uint8_t dpad = xBoxController->dpad();

    if (dpad & DPAD_LEFT) {
      baseRotationAngle = std::min(180, baseRotationAngle + sweepSpeed);
      armBaseRotation.write(baseRotationAngle);
    } else if (dpad & DPAD_RIGHT) {
      baseRotationAngle = std::max(0 , baseRotationAngle - sweepSpeed);
      armBaseRotation.write(baseRotationAngle);
    } 

    if (dpad & DPAD_UP) {
      stageOneAngle = std::max(0, stageOneAngle - sweepSpeed);
      stageOne.write(stageOneAngle);
    } else if (dpad & DPAD_DOWN) {
      stageOneAngle = std::min(180, stageOneAngle + sweepSpeed);
      stageOne.write(stageOneAngle);
    }  
    
    if (xBoxController->y()) {
      stageTwoAngle = std::min(180, stageTwoAngle + sweepSpeed);
      stageTwo.write(stageTwoAngle);
    } else if (xBoxController->a()) {
      stageTwoAngle = std::max(0, stageTwoAngle - sweepSpeed);
      stageTwo.write(stageTwoAngle);
    }

    if (xBoxController->x()) {
      wristAngle = std::min(180, wristAngle + sweepSpeed);
      wrist.write(wristAngle);
    } else if (xBoxController->b()) {
      wristAngle = std::max(0, wristAngle - sweepSpeed);
      wrist.write(wristAngle);
    }

    if (xBoxController->r2()) {
      clawValue = std::max(0, clawValue - sweepSpeed);
      claw.write(clawValue);
    } else if (xBoxController->r1()) {
      clawValue = std::min(180, clawValue + sweepSpeed);
      claw.write(clawValue);
    }



    Serial.print("Base Rotation Angle: ");
    Serial.println(baseRotationAngle);
    Serial.print("Stage One Angle: ");
    Serial.println(stageOneAngle);
    Serial.print("Stage Two Angle: ");
    Serial.println(stageTwoAngle);
    Serial.print("Wrist Angle: ");
    Serial.println(wristAngle);
    Serial.print("Claw Value: ");
    Serial.println(clawValue);

  } else {
    ACB_SmartCar.Move(Stop, 0);
  }
  delay(15);
}
