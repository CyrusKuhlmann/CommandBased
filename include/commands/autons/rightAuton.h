#pragma once

#include "command/instantCommand.h"
#include "command/parallelCommandGroup.h"
#include "command/parallelRaceGroup.h"
#include "command/sequence.h"
#include "command/waitCommand.h"
#include "commands/autons/autons.h"
#include "commands/drive/driveStraight.h"
#include "commands/drive/driveTime.h"
#include "commands/drive/followPath.h"
#include "commands/drive/moveToPoint.h"
#include "commands/drive/moveToPose.h"
#include "commands/drive/turnToHeading.h"
#include "path/catmullRom.h"
#include "path/purePursuit.h"
#include "path/pursuitPresets.h"
#include "subsystems/drivetrain.h"
#include "subsystems/intake.h"
#include "subsystems/levers.h"
#include "units/units.hpp"

/**
 * @brief Builds the right-side match autonomous as a Command*.
 *
 * Equivalent to right_auton() from pros-sim, but expressed as a non-blocking
 * command chain rather than sequential blocking calls.
 */
inline Command* makeRightAuton(Drivetrain* drivetrain, Intake* intake,
                               Levers* matchLoadLever, Levers* wingLever,
                               Levers* hoodLever) {
  return new Sequence({
      // Hood retract + Wings extend (instant, no subsystem requirement)
      hoodLever->retractCommand(),
      wingLever->extendCommand(),

      // Drive to first position
      new MoveToPoint(drivetrain, 44, -45, {.forwards = true, .maxSpeed = 55},
                      3000),

      // Extend hood
      hoodLever->extendCommand(),

      // Drive backward
      new MoveToPoint(drivetrain, 43, -30, {.forwards = false, .maxSpeed = 55},
                      6000),

      // Run drivetrain backward + score sequence
      new DriveTime(drivetrain, 300, -40),
      intake->scoreCommand(ScoringMode::SCORE_LOW),
      new WaitCommand(300 * units::millisecond),
      intake->scoreCommand(ScoringMode::SCORE_HIGH),
      new WaitCommand(1000 * units::millisecond),
      intake->stopCommand(),

      // Move to scoring position
      new MoveToPoint(drivetrain, 48, -49, {.forwards = true, .maxSpeed = 55},
                      1500),

      // Retract hood
      hoodLever->retractCommand(),

      // Turn and drive to goal
      new TurnToHeading(drivetrain, -45, {.maxSpeed = 50}, 1500),
      intake->scoreCommand(ScoringMode::SCORE_HIGH),
      new MoveToPoint(drivetrain, 8.5, -16, {.forwards = true, .maxSpeed = 55},
                      2000),

      // Wait then score low
      new WaitCommand(425 * units::millisecond),
      intake->scoreCommand(ScoringMode::SCORE_LOW),
      new WaitCommand(3000 * units::millisecond),
  });
}
