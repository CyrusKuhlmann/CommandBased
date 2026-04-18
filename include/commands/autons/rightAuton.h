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
    new MoveToPoint(drivetrain, 49, -47.25, {.forwards = true, .maxSpeed = 80},
                    1500, 2500),

    // Extend hood
      hoodLever->extendCommand(),

      // Drive backward
      new MoveToPoint(drivetrain, 49, -30, {.forwards = false, .maxSpeed = 65},
                      1200, 4000),

      // Run drivetrain backward + score sequence
      new DriveTime(drivetrain, 300, -40),
      intake->startScoringCommand(ScoringMode::SCORE_LOW),
      new WaitCommand(300 * units::millisecond),
      intake->startScoringCommand(ScoringMode::SCORE_HIGH),
      new WaitCommand(1000 * units::millisecond),
      intake->stopCommand(),

      new InstantCommand([drivetrain] {
        pros::lcd::print(0, "X: %.2f", drivetrain->getPosition()(0));
        pros::lcd::print(1, "Y: %.2f", drivetrain->getPosition()(1));
        pros::lcd::print(2, "Theta: %.2f", drivetrain->getHeading());
      }, {}),

      // Move to scoring position
      new DriveStraight(drivetrain, 22.5, {.forwards = true, .maxSpeed = 65},
                        2000),

      new InstantCommand([drivetrain] {
        pros::lcd::print(4, "X: %.2f", drivetrain->getPosition()(0));
        pros::lcd::print(5, "Y: %.2f", drivetrain->getPosition()(1));
        pros::lcd::print(6, "Theta: %.2f", drivetrain->getHeading());
      }, {}),



      // Retract hood
      hoodLever->retractCommand(),
      intake->startScoringCommand(ScoringMode::SCORE_HIGH),

      new TurnToHeading(drivetrain, -45, {.maxSpeed = 75}, 800),
      // Turn and drive to goal
      new MoveToPoint(drivetrain, 16, -15, {.forwards = true, .maxSpeed = 50},
                      300, 2000),

      // Wait then score low
      new WaitCommand(50 * units::millisecond),
      intake->startScoringCommand(ScoringMode::SCORE_LOW),
      new WaitCommand(3000 * units::millisecond),
  });
}
