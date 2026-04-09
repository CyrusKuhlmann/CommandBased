#include "commands/drive/moveToPose.h"

#include <algorithm>
#include <cmath>

MoveToPose::MoveToPose(Drivetrain* drivetrain, float x, float y, float theta,
                       MoveToPoseParams params, int timeout_ms)
    : m_drivetrain(drivetrain),
      m_targetX(x),
      m_targetY(y),
      m_targetTheta(theta),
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
                  drivetrain->getLateralSettings().largeErrorTimeout),
      m_finalTurnPID(drivetrain->getAngularSettings().kP,
                     drivetrain->getAngularSettings().kI,
                     drivetrain->getAngularSettings().kD,
                     drivetrain->getAngularSettings().windupRange, true),
      m_finalTurnSmallExit(drivetrain->getAngularSettings().smallError,
                           drivetrain->getAngularSettings().smallErrorTimeout),
      m_finalTurnLargeExit(drivetrain->getAngularSettings().largeError,
                           drivetrain->getAngularSettings().largeErrorTimeout) {
}

std::vector<Subsystem*> MoveToPose::getRequirements() { return {m_drivetrain}; }

void MoveToPose::initialize() {
  m_phase = Phase::BOOMERANG;
  m_startTime = pros::millis();

  m_lateralPID.reset();
  m_angularPID.reset();
  m_smallExit.reset();
  m_largeExit.reset();
  m_prevLateralOutput = 0;
  m_prevAngularOutput = 0;
}

void MoveToPose::execute() {
  if (m_phase == Phase::BOOMERANG) {
    Pose pose = m_drivetrain->getPose();

    float dx = m_targetX - pose.x;
    float dy = m_targetY - pose.y;
    float distanceToTarget = std::sqrt(dx * dx + dy * dy);

    // Compute carrot point
    float carrotX, carrotY;
    if (distanceToTarget > 1.0f) {
      float targetHeadingRad = m_targetTheta * M_PI / 180.0f;
      float carrotDistance = distanceToTarget * m_params.lead;
      carrotX = m_targetX - carrotDistance * std::sin(targetHeadingRad);
      carrotY = m_targetY - carrotDistance * std::cos(targetHeadingRad);
    } else {
      carrotX = m_targetX;
      carrotY = m_targetY;
    }

    float carrotDx = carrotX - pose.x;
    float carrotDy = carrotY - pose.y;
    float targetHeading =
        90.0f - std::atan2(carrotDy, carrotDx) * 180.0f / M_PI;

    if (!m_params.forwards) targetHeading += 180.0f;
    targetHeading = std::fmod(targetHeading, 360.0f);
    if (targetHeading < 0) targetHeading += 360.0f;

    float headingError = angleError(targetHeading, pose.theta);
    float direction = m_params.forwards ? 1.0f : -1.0f;

    float headingFactor = std::cos(headingError * M_PI / 180.0f);
    if (!m_params.forwards) headingFactor = -headingFactor;

    float lateralOutput = m_lateralPID.update(distanceToTarget) * headingFactor;
    float angularOutput = m_angularPID.update(headingError);

    const auto& latSettings = m_drivetrain->getLateralSettings();
    const auto& angSettings = m_drivetrain->getAngularSettings();

    lateralOutput = slew(lateralOutput, m_prevLateralOutput, latSettings.slew);
    angularOutput = slew(angularOutput, m_prevAngularOutput, angSettings.slew);
    m_prevLateralOutput = lateralOutput;
    m_prevAngularOutput = angularOutput;

    lateralOutput =
        clampValue(lateralOutput, -m_params.maxSpeed, m_params.maxSpeed);

    if (m_params.minSpeed != 0 && std::abs(lateralOutput) < m_params.minSpeed &&
        distanceToTarget > 1.0f) {
      lateralOutput = m_params.minSpeed * direction;
    }

    float left = lateralOutput + angularOutput;
    float right = lateralOutput - angularOutput;
    m_drivetrain->setPct(left, right);

    bool smallMet = m_smallExit.update(distanceToTarget);
    bool largeMet = m_largeExit.update(distanceToTarget);

    // Check if boomerang phase is done
    if (m_params.minSpeed != 0 && m_params.earlyExitRange != 0) {
      if (distanceToTarget < m_params.earlyExitRange) {
        // Early exit, no final turn
        return;
      }
    } else if (m_params.minSpeed == 0 && (smallMet || largeMet)) {
      beginFinalTurn();
    }
  } else {
    // FINAL_TURN phase
    float currentHeading = m_drivetrain->getHeading();
    float error = angleError(m_targetTheta, currentHeading);

    float output = m_finalTurnPID.update(error);
    output = slew(output, m_prevFinalTurnOutput,
                  m_drivetrain->getAngularSettings().slew);
    m_prevFinalTurnOutput = output;

    float turnMax = m_params.maxSpeed * 0.7f;
    output = clampValue(output, -turnMax, turnMax);

    m_drivetrain->setPct(output, -output);

    m_finalTurnSmallExit.update(std::abs(error));
    m_finalTurnLargeExit.update(std::abs(error));
  }
}

bool MoveToPose::isFinished() {
  if (m_timeout > 0 && ((int)pros::millis() - m_startTime) > m_timeout)
    return true;

  if (m_phase == Phase::BOOMERANG) {
    // Early exit with minSpeed
    if (m_params.minSpeed != 0 && m_params.earlyExitRange != 0) {
      Pose pose = m_drivetrain->getPose();
      float dx = m_targetX - pose.x;
      float dy = m_targetY - pose.y;
      if (std::sqrt(dx * dx + dy * dy) < m_params.earlyExitRange) return true;
    }
    return false;
  }

  // Final turn exit
  if (((int)pros::millis() - m_finalTurnStartTime) > 1500) return true;
  if (m_finalTurnSmallExit.getExit() || m_finalTurnLargeExit.getExit())
    return true;

  return false;
}

void MoveToPose::end(bool interrupted) {
  if (m_params.minSpeed == 0) {
    m_drivetrain->stop();
    m_drivetrain->setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
  }
}

void MoveToPose::beginFinalTurn() {
  m_phase = Phase::FINAL_TURN;
  m_finalTurnStartTime = pros::millis();
  m_finalTurnPID.reset();
  m_finalTurnSmallExit.reset();
  m_finalTurnLargeExit.reset();
  m_prevFinalTurnOutput = 0;
}

float MoveToPose::angleError(float target, float current) {
  float error = std::fmod(target - current + 180.0f, 360.0f);
  if (error < 0) error += 360.0f;
  return error - 180.0f;
}

float MoveToPose::slew(float target, float current, float maxChange) {
  if (maxChange == 0) return target;
  float change = target - current;
  if (change > maxChange) return current + maxChange;
  if (change < -maxChange) return current - maxChange;
  return target;
}
