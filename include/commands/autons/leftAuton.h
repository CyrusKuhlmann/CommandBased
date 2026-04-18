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
 * @brief Builds the left-side match autonomous as a Command*.
 *
 * X-mirrored version of makeRightAuton — all X coordinates are negated,
 * Y coordinates and everything else remain the same.
 */
inline Command* makeLeftAuton(Drivetrain* drivetrain, Intake* intake,
                              Levers* matchLoadLever, Levers* wingLever,
                              Levers* hoodLever) {
  return new Sequence({

    // Hood retract + Wings extend (instant, no subsystem requirement)
    hoodLever->retractCommand(),
    wingLever->extendCommand(),

    // Drive to first position
    new MoveToPoint(drivetrain, -50.5, -47.25, {.forwards = true, .maxSpeed = 80},
                    1500, 2500),

    // Extend hood
      hoodLever->extendCommand(),

      // Drive backward
      new MoveToPoint(drivetrain, -51, -28.5, {.forwards = false, .maxSpeed = 65},
                      1200, 2500),

      // Run drivetrain backward + score sequence
      new DriveTime(drivetrain, 300, -40),
      intake->startScoringCommand(ScoringMode::SCORE_LOW),
      new WaitCommand(300 * units::millisecond),
      intake->startScoringCommand(ScoringMode::SCORE_HIGH),
      new WaitCommand(1000 * units::millisecond),
      intake->stopCommand(),

    //   new TurnToHeading(drivetrain, 50, {.maxSpeed = 75}, 3000),

    //   intake->startScoringCommand(ScoringMode::SCORE_HIGH),
    //   hoodLever->retractCommand(),

    //   new MoveToPoint(drivetrain, -14, -16, {.forwards = true, .maxSpeed = 50},
    //                   4000),
      
      new DriveStraight(drivetrain, 22.5, {.forwards = true, .maxSpeed = 65},
                        2000),

        intake->startScoringCommand(ScoringMode::SCORE_HIGH),
        hoodLever->retractCommand(),

      new TurnToHeading(drivetrain, 45, {.maxSpeed = 75}, 1200),

      new MoveToPoint(drivetrain, -14, -16, {.forwards = true, .maxSpeed = 65},
                      800, 2000),

      new TurnToHeading(drivetrain, -129, {.maxSpeed = 75}, 1200),

      new DriveStraight(drivetrain, 9, {.forwards = false, .maxSpeed = 50},
                        2000),
      
      hoodLever->extendCommand(),
      intake->startScoringCommand(ScoringMode::SCORE_LOW),
      new WaitCommand(100 * units::millisecond),
      intake->startScoringCommand(ScoringMode::SCORE_MIDDLE),
      new WaitCommand(3000 * units::millisecond),

      
  });
}
