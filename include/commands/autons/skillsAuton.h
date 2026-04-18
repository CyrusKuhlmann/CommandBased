#pragma once

#include "command/instantCommand.h"
#include "command/parallelCommandGroup.h"
#include "command/parallelRaceGroup.h"
#include "command/sequence.h"
#include "command/waitCommand.h"
#include "commands/autons/autons.h"
#include "commands/drive/driveStraight.h"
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

// ═══════════════════════════════════════════════════════════════════
//  Skills paths (file-scope, built once)
// ═══════════════════════════════════════════════════════════════════

inline CatmullRomPath skillsPath1({
    {18, -18, -225},
    {42, -38.5, -276},
    {47, -29, 0},
    {47, -23, 0},
});

inline CatmullRomPath skillsPath2({
    {47, -47, 0},
    {60, -33, 0},
    {60, 25, 0},
    {52, 35, -90},
    {47, 27, 180},
    {47, 23, 180},
});

inline CatmullRomPath skillsPath3({
    {47, 23, 0},
    {47, 27, 0},
    {39, 39, -55},
    {0, 37, -95},
    {-33, 35, -80},
    {-47, 50, 0},
});

inline PurePursuitController skillsPursuit(CONFIG::TRACK_WIDTH);

/**
 * @brief Builds the programming-skills autonomous as a Command*.
 *
 * Equivalent to skills_auton() from pros-sim.
 */
inline Command* makeSkillsAuton(Drivetrain* drivetrain, Intake* intake,
                                Levers* matchLoadLever, Levers* wingLever,
                                Levers* hoodLever) {
  return new Sequence({
      // Phase 1: Score first triball
      new MoveToPoint(drivetrain, 9, -33.5, {.forwards = true, .maxSpeed = 50},
                      1500, 2500),
      new TurnToHeading(drivetrain, 45, {.maxSpeed = 50}, 2000),
      intake->startScoringCommand(ScoringMode::SCORE_HIGH),
      // Wiggle approximated as driveTime + small turn moves
      new DriveStraight(drivetrain, 22, {.forwards = true, .maxSpeed = 45},
                        3000),

      // Reverse to second position
      new MoveToPoint(drivetrain, 25.5, -25.25,
                      {.forwards = false, .maxSpeed = 60}, 800, 1200),
      new TurnToHeading(drivetrain, -43, {.maxSpeed = 50}, 2000),
      new MoveToPoint(drivetrain, 13.25, -12.5,
                      {.forwards = true, .maxSpeed = 50, .earlyExitRange = 1.5},
                      800, 1200),
      intake->startScoringCommand(ScoringMode::SCORE_LOW),
      new DriveStraight(drivetrain, 5, {.forwards = true, .maxSpeed = 15},
                        2000),
      new WaitCommand(3000 * units::millisecond),
      intake->stopCommand(),
      new DriveStraight(drivetrain, 7,
                        {.forwards = false,
                         .maxSpeed = 35,
                         .minSpeed = 15,
                         .earlyExitRange = 3},
                        2000),

      // Phase 2: Path 1 (reverse precise)
      new FollowPath(drivetrain, skillsPath1, skillsPursuit,
                     PursuitPreset::REVERSE_PRECISE),

      // Match load lever extend + drive to wall
      matchLoadLever->extendCommand(),
      new MoveToPoint(drivetrain, 47, -45.5, {.forwards = true, .maxSpeed = 40},
                      2000, 4000),
      new DriveStraight(drivetrain, 7.5, {.forwards = true, .maxSpeed = 20},
                        1500),

      // Wings extend
      wingLever->extendCommand(),

      // Phase 3: Path 2 (reverse precise)
      new FollowPath(drivetrain, skillsPath2, skillsPursuit,
                     PursuitPreset::REVERSE_PRECISE),

      // Score high
      hoodLever->extendCommand(),
      intake->startScoringCommand(ScoringMode::SCORE_HIGH),
      new WaitCommand(3000 * units::millisecond),

      // Reset for next cycle
      hoodLever->retractCommand(),
      matchLoadLever->extendCommand(),
      new MoveToPoint(drivetrain, 47, 48, {.forwards = true, .maxSpeed = 40},
                      800, 1200),
      new DriveStraight(drivetrain, 7.5, {.forwards = true, .maxSpeed = 20},
                        1500),

      // Back up and score again
      new MoveToPoint(drivetrain, 47, 23, {.forwards = false, .maxSpeed = 40},
                      800, 1200),
      hoodLever->extendCommand(),
      intake->startScoringCommand(ScoringMode::SCORE_HIGH),
      new WaitCommand(3000 * units::millisecond),
      matchLoadLever->retractCommand(),

      // Phase 4: Path 3 (precise)
      new FollowPath(drivetrain, skillsPath3, skillsPursuit,
                     PursuitPreset::PRECISE),

      // Drive to far side
      new MoveToPoint(drivetrain, -47, 23, {.forwards = false, .maxSpeed = 40},
                      800, 1200),

      // Score on far side
      matchLoadLever->extendCommand(),
      hoodLever->retractCommand(),
      intake->startScoringCommand(ScoringMode::SCORE_HIGH),
      new MoveToPoint(drivetrain, -47, 45, {.forwards = true, .maxSpeed = 40},
                      800, 1200),
      new DriveStraight(drivetrain, 7.5, {.forwards = true, .maxSpeed = 20},
                        1500),

      // Final back up + score
      new MoveToPoint(drivetrain, -47, 23, {.forwards = false, .maxSpeed = 40},
                      800, 1200),
      hoodLever->extendCommand(),
      intake->startScoringCommand(ScoringMode::SCORE_HIGH),
      new WaitCommand(3000 * units::millisecond),
  });
}
