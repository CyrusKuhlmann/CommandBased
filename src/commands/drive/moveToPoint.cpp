#include "commands/drive/moveToPoint.h"

#include <algorithm>
#include <cmath>

MoveToPoint::MoveToPoint(Drivetrain* drivetrain, float x, float y,
                         MoveToPointParams params, int turnTimeout_ms,
                         int driveTimeout_ms)
    : m_drivetrain(drivetrain),
      m_targetX(x),
      m_targetY(y),
      m_params(params),
      m_turnTimeoutParam(turnTimeout_ms),
      m_driveTimeoutParam(driveTimeout_ms),
      m_turnPID(drivetrain->getAngularSettings().kP,
                drivetrain->getAngularSettings().kI,
                drivetrain->getAngularSettings().kD,
                drivetrain->getAngularSettings().windupRange, true),
      m_turnSmallExit(drivetrain->getAngularSettings().smallError,
                      drivetrain->getAngularSettings().smallErrorTimeout),
      m_turnLargeExit(drivetrain->getAngularSettings().largeError,
                      drivetrain->getAngularSettings().largeErrorTimeout),
      m_lateralPID(drivetrain->getLateralSettings().kP,
                   drivetrain->getLateralSettings().kI,
                   drivetrain->getLateralSettings().kD,
                   drivetrain->getLateralSettings().windupRange, false),
      m_headingPID(drivetrain->getAngularSettings().kP,
                   drivetrain->getAngularSettings().kI,
                   drivetrain->getAngularSettings().kD,
                   drivetrain->getAngularSettings().windupRange, true),
      m_driveSmallExit(drivetrain->getLateralSettings().smallError,
                       drivetrain->getLateralSettings().smallErrorTimeout),
      m_driveLargeExit(drivetrain->getLateralSettings().largeError,
                       drivetrain->getLateralSettings().largeErrorTimeout) {}

std::vector<Subsystem*> MoveToPoint::getRequirements() {
  return {m_drivetrain};
}

void MoveToPoint::initialize() {
  m_phase = Phase::TURNING;
  m_startTime = pros::millis();
  m_turnStartTime = pros::millis();
  m_turnTimeout = m_turnTimeoutParam;
  m_driveTimeout = m_driveTimeoutParam;

  // Resolve turn speed: use dedicated turnMaxSpeed if set, otherwise maxSpeed
  m_effectiveTurnMaxSpeed =
      m_params.turnMaxSpeed > 0 ? m_params.turnMaxSpeed : m_params.maxSpeed;

  m_turnPID.reset();
  m_turnSmallExit.reset();
  m_turnLargeExit.reset();
  m_prevTurnOutput = 0;

  // Calculate heading to target
  Pose pose = m_drivetrain->getPose();
  float dx = m_targetX - pose.x;
  float dy = m_targetY - pose.y;
  m_targetHeading = 90.0f - std::atan2(dy, dx) * 180.0f / M_PI;

  if (!m_params.forwards) {
    m_targetHeading += 180.0f;
  }
  m_targetHeading = std::fmod(m_targetHeading, 360.0f);
  if (m_targetHeading < 0) m_targetHeading += 360.0f;
}

void MoveToPoint::execute() {
  if (m_phase == Phase::TURNING) {
    float currentHeading = m_drivetrain->getHeading();
    float error = angleError(m_targetHeading, currentHeading);

    float output = m_turnPID.update(error);
    output =
        slew(output, m_prevTurnOutput, m_drivetrain->getAngularSettings().slew);
    m_prevTurnOutput = output;
    output = clampValue(output, -m_effectiveTurnMaxSpeed, m_effectiveTurnMaxSpeed);

    if (m_params.minSpeed != 0 && std::abs(output) < m_params.minSpeed &&
        std::abs(error) > 0.5f) {
      output = (output > 0 ? m_params.minSpeed : -m_params.minSpeed);
    }

    m_drivetrain->setPct(output, -output);

    m_turnSmallExit.update(std::abs(error));
    m_turnLargeExit.update(std::abs(error));

    // Check if turn phase is done
    bool turnDone = false;
    if (m_turnTimeout > 0 &&
        ((int)pros::millis() - m_turnStartTime) > m_turnTimeout)
      turnDone = true;
    // Match TurnToHeading exit logic: use earlyExitRange when minSpeed != 0,
    // otherwise use small/large exit conditions
    if (m_params.minSpeed != 0 && m_params.earlyExitRange > 0) {
      if (std::abs(error) < m_params.earlyExitRange) turnDone = true;
    } else if (m_params.minSpeed == 0 &&
               (m_turnSmallExit.getExit() || m_turnLargeExit.getExit())) {
      turnDone = true;
    }

    if (turnDone) {
      beginDrivingPhase();
    }
  } else {
    // DRIVING phase
    Eigen::Vector2d currentXY = m_drivetrain->getPosition();
    float currentHeading = m_drivetrain->getHeading();

    float distTraveled = (currentXY - m_driveStartXY).norm();
    float distError = m_driveDistance - distTraveled;
    float headingError = angleError(m_driveHeading, currentHeading);

    float direction = m_params.forwards ? 1.0f : -1.0f;

    float latOutput = m_lateralPID.update(distError) * direction;
    float angOutput = m_headingPID.update(headingError);

    const auto& latSettings = m_drivetrain->getLateralSettings();
    const auto& angSettings = m_drivetrain->getAngularSettings();

    latOutput = slew(latOutput, m_prevLateralOutput, latSettings.slew);
    angOutput = slew(angOutput, m_prevHeadingOutput, angSettings.slew * 0.5f);
    m_prevLateralOutput = latOutput;
    m_prevHeadingOutput = angOutput;

    latOutput = clampValue(latOutput, -m_params.maxSpeed, m_params.maxSpeed);

    if (m_params.minSpeed != 0 && std::abs(latOutput) < m_params.minSpeed &&
        distError > 0.5f) {
      latOutput = m_params.minSpeed * direction;
    }

    float left = latOutput + angOutput;
    float right = latOutput - angOutput;
    m_drivetrain->setPct(left, right);

    m_driveSmallExit.update(std::abs(distError));
    m_driveLargeExit.update(std::abs(distError));
  }
}

bool MoveToPoint::isFinished() {
  // Overall timeout
  int totalTimeout = m_turnTimeoutParam + m_driveTimeoutParam;
  if (totalTimeout > 0 && ((int)pros::millis() - m_startTime) > totalTimeout)
    return true;

  if (m_phase == Phase::TURNING) return false;

  // Driving phase exit conditions
  Eigen::Vector2d currentXY = m_drivetrain->getPosition();
  float distTraveled = (currentXY - m_driveStartXY).norm();
  float distError = m_driveDistance - distTraveled;

  if (m_driveTimeout > 0 &&
      ((int)pros::millis() - m_driveStartTime) > m_driveTimeout)
    return true;

  if (m_params.minSpeed != 0 && m_params.earlyExitRange != 0) {
    if (std::abs(distError) < m_params.earlyExitRange) return true;
  } else if (m_params.minSpeed == 0 &&
             (m_driveSmallExit.getExit() || m_driveLargeExit.getExit())) {
    return true;
  }
  return false;
}

void MoveToPoint::end(bool interrupted) {
  if (m_params.minSpeed == 0) {
    m_drivetrain->stop();
    m_drivetrain->setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
  }
}

void MoveToPoint::beginDrivingPhase() {
  m_phase = Phase::DRIVING;
  m_driveStartTime = pros::millis();

  m_lateralPID.reset();
  m_headingPID.reset();
  m_driveSmallExit.reset();
  m_driveLargeExit.reset();
  m_prevLateralOutput = 0;
  m_prevHeadingOutput = 0;

  Pose pose = m_drivetrain->getPose();
  m_driveStartXY = m_drivetrain->getPosition();
  m_driveHeading = pose.theta;

  float dx = m_targetX - pose.x;
  float dy = m_targetY - pose.y;
  m_driveDistance = std::sqrt(dx * dx + dy * dy);
}

float MoveToPoint::angleError(float target, float current) {
  float error = std::fmod(target - current + 180.0f, 360.0f);
  if (error < 0) error += 360.0f;
  return error - 180.0f;
}

float MoveToPoint::slew(float target, float current, float maxChange) {
  if (maxChange == 0) return target;
  float change = target - current;
  if (change > maxChange) return current + maxChange;
  if (change < -maxChange) return current - maxChange;
  return target;
}
