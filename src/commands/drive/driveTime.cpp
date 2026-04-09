#include "commands/drive/driveTime.h"

#include <cmath>

DriveTime::DriveTime(Drivetrain* drivetrain, float time_ms, float speed_percent)
    : m_drivetrain(drivetrain), m_duration(time_ms), m_speed(speed_percent) {}

std::vector<Subsystem*> DriveTime::getRequirements() { return {m_drivetrain}; }

void DriveTime::initialize() {
  m_startHeading = m_drivetrain->getHeading();
  m_startTime = pros::millis();
}

void DriveTime::execute() {
  float currentHeading = m_drivetrain->getHeading();
  float headingError = angleError(m_startHeading, currentHeading);
  float headingCorrection = KP_HEADING * headingError;

  float left = m_speed + headingCorrection;
  float right = m_speed - headingCorrection;

  left = clampValue(left, -std::abs(m_speed), std::abs(m_speed));
  right = clampValue(right, -std::abs(m_speed), std::abs(m_speed));

  m_drivetrain->setPct(left, right);
}

bool DriveTime::isFinished() {
  return ((int)pros::millis() - m_startTime) >= (int)m_duration;
}

void DriveTime::end(bool interrupted) { m_drivetrain->stop(); }

float DriveTime::angleError(float target, float current) {
  float error = std::fmod(target - current + 180.0f, 360.0f);
  if (error < 0) error += 360.0f;
  return error - 180.0f;
}
