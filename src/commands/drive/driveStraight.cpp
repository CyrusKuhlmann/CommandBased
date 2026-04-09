#include "commands/drive/driveStraight.h"

#include <algorithm>
#include <cmath>

DriveStraight::DriveStraight(Drivetrain* drivetrain, float distance_inches,
                             DriveStraightParams params, int timeout_ms)
    : m_drivetrain(drivetrain),
      m_distance(std::abs(distance_inches)),
      m_params(params),
      m_timeout(timeout_ms),
      m_lateralPID(drivetrain->getLateralSettings().kP,
                   drivetrain->getLateralSettings().kI,
                   drivetrain->getLateralSettings().kD,
                   drivetrain->getLateralSettings().windupRange, false),
      m_angularPID(drivetrain->getAngularSettings().kP,
                   drivetrain->getAngularSettings().kI,
                   drivetrain->getAngularSettings().kD,
                   drivetrain->getAngularSettings().windupRange, true),
      m_smallExit(drivetrain->getLateralSettings().smallError,
                  drivetrain->getLateralSettings().smallErrorTimeout),
      m_largeExit(drivetrain->getLateralSettings().largeError,
                  drivetrain->getLateralSettings().largeErrorTimeout) {}

std::vector<Subsystem*> DriveStraight::getRequirements() {
  return {m_drivetrain};
}

void DriveStraight::initialize() {
  m_lateralPID.reset();
  m_angularPID.reset();
  m_smallExit.reset();
  m_largeExit.reset();
  m_prevLateralOutput = 0;
  m_prevAngularOutput = 0;
  m_distanceTraveled = 0;
  m_startXY = m_drivetrain->getPosition();
  m_startHeading = m_drivetrain->getHeading();
  m_startTime = pros::millis();
}

void DriveStraight::execute() {
  Eigen::Vector2d currentXY = m_drivetrain->getPosition();
  float currentHeading = m_drivetrain->getHeading();

  m_distanceTraveled = (currentXY - m_startXY).norm();
  float distanceError = m_distance - m_distanceTraveled;
  float headingError = angleError(m_startHeading, currentHeading);

  float direction = m_params.forwards ? 1.0f : -1.0f;

  float lateralOutput = m_lateralPID.update(distanceError) * direction;
  float angularOutput = m_angularPID.update(headingError);

  const auto& latSettings = m_drivetrain->getLateralSettings();
  const auto& angSettings = m_drivetrain->getAngularSettings();

  lateralOutput = slew(lateralOutput, m_prevLateralOutput, latSettings.slew);
  angularOutput =
      slew(angularOutput, m_prevAngularOutput, angSettings.slew * 0.5f);
  m_prevLateralOutput = lateralOutput;
  m_prevAngularOutput = angularOutput;

  lateralOutput =
      clampValue(lateralOutput, -m_params.maxSpeed, m_params.maxSpeed);

  if (m_params.minSpeed != 0 && std::abs(lateralOutput) < m_params.minSpeed &&
      distanceError > 0.5f) {
    lateralOutput = m_params.minSpeed * direction;
  }

  // arcade: left = throttle + turn, right = throttle - turn
  float left = lateralOutput + angularOutput;
  float right = lateralOutput - angularOutput;
  m_drivetrain->setPct(left, right);

  m_smallExit.update(std::abs(distanceError));
  m_largeExit.update(std::abs(distanceError));
}

bool DriveStraight::isFinished() {
  if (m_timeout > 0 && ((int)pros::millis() - m_startTime) > m_timeout)
    return true;

  float distanceError = m_distance - m_distanceTraveled;

  if (m_params.minSpeed != 0 && m_params.earlyExitRange != 0) {
    if (std::abs(distanceError) < m_params.earlyExitRange) return true;
  } else if (m_params.minSpeed == 0 &&
             (m_smallExit.getExit() || m_largeExit.getExit())) {
    return true;
  }
  return false;
}

void DriveStraight::end(bool interrupted) {
  if (m_params.minSpeed == 0) {
    m_drivetrain->stop();
    m_drivetrain->setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
  }
}

float DriveStraight::angleError(float target, float current) {
  float error = std::fmod(target - current + 180.0f, 360.0f);
  if (error < 0) error += 360.0f;
  return error - 180.0f;
}

float DriveStraight::slew(float target, float current, float maxChange) {
  if (maxChange == 0) return target;
  float change = target - current;
  if (change > maxChange) return current + maxChange;
  if (change < -maxChange) return current - maxChange;
  return target;
}
