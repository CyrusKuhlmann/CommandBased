#pragma once

#include "command/command.h"
#include "commands/autons/autons.h"
#include "commands/autons/leftAuton.h"
#include "commands/autons/rightAuton.h"
#include "commands/autons/skillsAuton.h"
#include "commands/drive/followPath.h"
#include "path/catmullRom.h"
#include "path/purePursuit.h"
#include "path/pursuitPresets.h"
#include "subsystems/drivetrain.h"
#include "subsystems/intake.h"
#include "subsystems/levers.h"

/**
 * @brief Builds and returns the command for the selected autonomous routine.
 *
 * Call this once in autonomous() to get a schedulable Command*.
 */
inline Command* buildAutonCommand(Auton selection, Drivetrain* drivetrain,
                                  Intake* intake, Levers* matchLoadLever,
                                  Levers* wingLever, Levers* hoodLever) {
  switch (selection) {
    case Auton::RIGHT:
      return makeRightAuton(drivetrain, intake, matchLoadLever, wingLever,
                            hoodLever);

    case Auton::SKILLS:
      return makeSkillsAuton(drivetrain, intake, matchLoadLever, wingLever,
                             hoodLever);

    case Auton::TEST: {
      // Avoid static — a second call would reuse mutated state
      auto* testPP = new PurePursuitController(CONFIG::TRACK_WIDTH);
      auto* testPath = new CatmullRomPath({
          {9, -45, 90},
          {30, -45, 90},
          {45, -30, 0},
          {45, -10, 0},
      });
      return new FollowPath(drivetrain, *testPath, *testPP,
                            PursuitPreset::BALANCED);
    }

    case Auton::LEFT:
      return makeLeftAuton(drivetrain, intake, matchLoadLever, wingLever,
                           hoodLever);

    default:
      return new InstantCommand([] {}, {});
  }
}
