#include "subsystems/drivetrain.h"

Drivetrain::Drivetrain(std::initializer_list<std::int8_t> left_ports,
                       std::initializer_list<std::int8_t> right_ports,
                       int imu_port, int lateral_rot_port,
                       CONFIG::MotionControllerSettings lateral,
                       CONFIG::MotionControllerSettings angular)
    : leftMotors(left_ports),
      rightMotors(right_ports),
      imu(imu_port),
      lateralRot(lateral_rot_port),
      odom(imu, leftMotors, rightMotors, lateralRot),
      pfLoc(odom),
      lateralSettings(lateral),
      angularSettings(angular) {}

void Drivetrain::periodic() {
  // Update odometry every scheduler tick (10ms)
  odom.update();

  // Update particle filter only if enabled
  if (useParticleFilter) {
    pfLoc.update();
  }
}

// ── Motor control ──

void Drivetrain::setPct(double left, double right) {
  leftMotors.move(static_cast<int32_t>(left / 100.0 * 127.0));
  rightMotors.move(static_cast<int32_t>(right / 100.0 * 127.0));
}

void Drivetrain::stop() {
  leftMotors.move(0);
  rightMotors.move(0);
}

void Drivetrain::setBrakeMode(pros::motor_brake_mode_e mode) {
  leftMotors.set_brake_mode(mode);
  rightMotors.set_brake_mode(mode);
}

// ── State access ──

Eigen::Matrix<double, 2, 1> Drivetrain::getPosition() {
  return useParticleFilter ? pfLoc.get_xy_inches() : odom.get_xy_inches();
}

double Drivetrain::getHeading() { return odom.get_theta_degrees(); }

Pose Drivetrain::getPose() {
  auto xy = getPosition();
  return Pose(xy(0), xy(1), odom.get_theta_degrees());
}

IRobotState& Drivetrain::getState() {
  if (useParticleFilter) return pfLoc;
  return odom;
}

const CONFIG::MotionControllerSettings& Drivetrain::getLateralSettings() const {
  return lateralSettings;
}

const CONFIG::MotionControllerSettings& Drivetrain::getAngularSettings() const {
  return angularSettings;
}

// ── Initialization ──

void Drivetrain::resetSensors() {
  leftMotors.tare_position_all();
  rightMotors.tare_position_all();
  lateralRot.reset_position();
  imu.reset(true);
}

void Drivetrain::setStartPose(double x, double y, double theta) {
  odom.manual_set_xy_theta(x, y, theta);
}

void Drivetrain::initializeLocalization(float x, float y) {
  if (useParticleFilter) {
    pfLoc.initialize(x, y);
  }
}

void Drivetrain::resetAll(double x, double y, double theta) {
  // 1. Tare hardware sensors
  resetSensors();
  // 2. Reset odom pods + all odom state (must come AFTER sensor tare)
  odom.reset(x, y, theta);
  // 3. Re-seed particle filter around the new start pose
  if (useParticleFilter) {
    pfLoc.initialize(static_cast<float>(x), static_cast<float>(y));
  }
}

// ── Teleop command factories ──

RunCommand* Drivetrain::tank(pros::Controller& controller) {
  return new RunCommand(
      [this, &controller]() {
        double left = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        double right = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
        leftMotors.move(static_cast<int32_t>(left));
        rightMotors.move(static_cast<int32_t>(right));
      },
      {this});
}

RunCommand* Drivetrain::arcade(pros::Controller& controller) {
  return new RunCommand(
      [this, &controller]() {
        double throttle =
            controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        double turn = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        leftMotors.move(static_cast<int32_t>(throttle + turn));
        rightMotors.move(static_cast<int32_t>(throttle - turn));
      },
      {this});
}
