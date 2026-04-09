#pragma once

#include "api.h"
#include "command/instantCommand.h"
#include "command/runCommand.h"
#include "command/subsystem.h"

/**
 * @brief Scoring mode for the 3-roller intake mechanism.
 */
enum class ScoringMode { SCORE_HIGH, SCORE_MIDDLE, SCORE_LOW };

/**
 * @brief 3-roller intake subsystem adapted from pros-sim.
 *
 * Bottom roller: 11W blue motor
 * Middle roller: 5.5W motor
 * Top roller:    5.5W motor (reversed)
 */
class Intake : public Subsystem {
 private:
  pros::Motor bottomRoller;
  pros::Motor middleRoller;
  pros::Motor topRoller;
  int speed;

 public:
  Intake(pros::Motor bottom, pros::Motor middle, pros::Motor top,
         int defaultSpeed = 127);

  void periodic() override;

  // ── Direct mutation methods ──

  void scoreHighGoal();    // bottom CCW, middle CCW, top CW
  void scoreMiddleGoal();  // bottom CCW, middle CCW, top CCW
  void scoreLowGoal();     // bottom CW,  middle CW,  top CCW
  void stop();
  void setSpeed(int newSpeed);

  // ── Command factories ──

  /**
   * @brief RunCommand that continuously drives the rollers in the given mode.
   */
  RunCommand* scoreCommand(ScoringMode mode);

  /**
   * @brief RunCommand that moves all rollers at a signed percentage [-1, 1].
   */
  RunCommand* pctCommand(double pct);

  /**
   * @brief InstantCommand that stops all rollers immediately.
   */
  InstantCommand* stopCommand();

  ~Intake() override = default;
};
