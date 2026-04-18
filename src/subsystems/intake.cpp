#include "subsystems/intake.h"

Intake::Intake(pros::Motor bottom, pros::Motor middle, pros::Motor top,
               int defaultSpeed)
    : bottomRoller(std::move(bottom)),
      middleRoller(std::move(middle)),
      topRoller(std::move(top)),
      speed(defaultSpeed) {}

void Intake::periodic() {
  // Optional: read sensors, print telemetry
}

// High goal: bottom CCW, middle CCW, top CW
void Intake::scoreHighGoal() {
  bottomRoller.move(-speed);
  middleRoller.move(-speed);
  topRoller.move(-speed);
}

// Middle goal: bottom CCW, middle CCW, top CCW
void Intake::scoreMiddleGoal() {
  bottomRoller.move(-speed);
  middleRoller.move(-speed);
  topRoller.move(speed);
}

// Low goal: bottom CW, middle CW, top CCW
void Intake::scoreLowGoal() {
  bottomRoller.move(speed);
  middleRoller.move(speed);
  topRoller.move(speed);
}

void Intake::stop() {
  bottomRoller.move(0);
  middleRoller.move(0);
  topRoller.move(0);
}

void Intake::setSpeed(int newSpeed) { speed = newSpeed; }

RunCommand* Intake::scoreCommand(ScoringMode mode) {
  return new RunCommand(
      [this, mode]() {
        switch (mode) {
          case ScoringMode::SCORE_HIGH:
            scoreHighGoal();
            break;
          case ScoringMode::SCORE_MIDDLE:
            scoreMiddleGoal();
            break;
          case ScoringMode::SCORE_LOW:
            scoreLowGoal();
            break;
        }
      },
      {this});
}

InstantCommand* Intake::startScoringCommand(ScoringMode mode) {
  return new InstantCommand(
      [this, mode]() {
        switch (mode) {
          case ScoringMode::SCORE_HIGH:
            scoreHighGoal();
            break;
          case ScoringMode::SCORE_MIDDLE:
            scoreMiddleGoal();
            break;
          case ScoringMode::SCORE_LOW:
            scoreLowGoal();
            break;
        }
      },
      {this});
}

RunCommand* Intake::pctCommand(double pct) {
  return new RunCommand(
      [this, pct]() {
        auto v = static_cast<int>(pct * 127.0);
        bottomRoller.move(v);
        middleRoller.move(v);
        topRoller.move(v);
      },
      {this});
}

InstantCommand* Intake::stopCommand() {
  return new InstantCommand([this]() { stop(); }, {});
}
