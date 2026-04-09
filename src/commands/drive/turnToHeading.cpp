#include "commands/drive/turnToHeading.h"

#include <algorithm>
#include <cmath>

TurnToHeading::TurnToHeading(Drivetrain* drivetrain, float target_degrees,
                             TurnToHeadingParams params, int timeout_ms)
    : m_drivetrain(drivetrain),
      m_target(target_degrees),
      m_params(params),
      m_timeout(timeout_ms),
      m_angularPID(drivetrain->getAngularSettings().kP,
                   drivetrain->getAngularSettings().kI,
                   drivetrain->getAngularSettings().kD,
                   drivetrain->getAngularSettings().windupRange, true),
      m_smallExit(drivetrain->getAngularSettings().smallError,
                  drivetrain->getAngularSettings().smallErrorTimeout),
      m_largeExit(drivetrain->getAngularSettings().largeError,
                  drivetrain->getAngularSettings().largeErrorTimeout) {}

std::vector<Subsystem*> TurnToHeading::getRequirements() {
  return {m_drivetrain};
}

void TurnToHeading::initialize() {
  m_angularPID.reset();
  m_smallExit.reset();
  m_largeExit.reset();
  m_prevOutput = 0;
  m_startHeading = m_drivetrain->getHeading();
  m_startTime = pros::millis();
}

void TurnToHeading::execute() {
  float currentHeading = m_drivetrain->getHeading();
  float error = angleError(m_target, currentHeading);

  float output = m_angularPID.update(error);
  output = slew(output, m_prevOutput, m_drivetrain->getAngularSettings().slew);
  m_prevOutput = output;

  output = clampValue(output, -m_params.maxSpeed, m_params.maxSpeed);

  if (m_params.minSpeed != 0 && std::abs(output) < m_params.minSpeed &&
      std::abs(error) > 0.5f) {
    output = (output > 0 ? m_params.minSpeed : -m_params.minSpeed);
  }

  // tank: left = output, right = -output (point turn)
  m_drivetrain->setPct(output, -output);

  m_smallExit.update(std::abs(error));
  m_largeExit.update(std::abs(error));
}

bool TurnToHeading::isFinished() {
  if (m_timeout > 0 && ((int)pros::millis() - m_startTime) > m_timeout)
    return true;

  float currentHeading = m_drivetrain->getHeading();
  float error = angleError(m_target, currentHeading);

  if (m_params.minSpeed != 0 && m_params.earlyExitRange != 0) {
    if (std::abs(error) < m_params.earlyExitRange) return true;
  } else if (m_params.minSpeed == 0 &&
             (m_smallExit.getExit() || m_largeExit.getExit())) {
    return true;
  }
  return false;
}

void TurnToHeading::end(bool interrupted) {
  if (m_params.minSpeed == 0) {
    m_drivetrain->stop();
    m_drivetrain->setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
  }
}

float TurnToHeading::angleError(float target, float current) {
  float error = std::fmod(target - current + 180.0f, 360.0f);
  if (error < 0) error += 360.0f;
  return error - 180.0f;
}

float TurnToHeading::slew(float target, float current, float maxChange) {
  if (maxChange == 0) return target;
  float change = target - current;
  if (change > maxChange) return current + maxChange;
  if (change < -maxChange) return current - maxChange;
  return target;
}
