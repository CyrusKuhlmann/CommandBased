#pragma once

#include "api.h"
#include "command/runCommand.h"
#include "command/subsystem.h"
#include "config.h"
#include "localization/iRobotState.h"
#include "localization/odom.h"
#include "localization/pfLocalization.h"
#include "path/catmullRom.h"

/**
 * @brief Drivetrain subsystem owning motors, sensors, and localization.
 *
 * periodic() updates odometry and particle filter every scheduler tick.
 */
class Drivetrain : public Subsystem {
 private:
  pros::MotorGroup leftMotors;
  pros::MotorGroup rightMotors;
  pros::Imu imu;
  pros::Rotation lateralRot;

  Odom odom;
  PFLocalization pfLoc;

  CONFIG::MotionControllerSettings lateralSettings;
  CONFIG::MotionControllerSettings angularSettings;

 public:
  Drivetrain(std::initializer_list<std::int8_t> left_ports,
             std::initializer_list<std::int8_t> right_ports, int imu_port,
             int lateral_rot_port, CONFIG::MotionControllerSettings lateral,
             CONFIG::MotionControllerSettings angular);

  void periodic() override;

  // ── Motor control ──

  /** Set left/right as percentages [-100, 100]. */
  void setPct(double left, double right);
  void stop();
  void setBrakeMode(pros::motor_brake_mode_e mode);

  // ── State access (used by motion commands) ──

  Eigen::Matrix<double, 2, 1> getPosition();
  double getHeading();
  Pose getPose();
  IRobotState& getState();

  const CONFIG::MotionControllerSettings& getLateralSettings() const;
  const CONFIG::MotionControllerSettings& getAngularSettings() const;

  // ── Initialization helpers ──

  void resetSensors();
  void setStartPose(double x, double y, double theta);
  void initializeLocalization(float x, float y);

  // ── Teleop command factories ──

  RunCommand* tank(pros::Controller& controller);
  RunCommand* arcade(pros::Controller& controller);

  ~Drivetrain() override = default;
};