#pragma once

#include "api.h"
#include "command/commandController.h"
#include "command/commandScheduler.h"
#include "command/parallelRaceGroup.h"
#include "command/runCommand.h"
#include "command/sequence.h"
#include "command/waitCommand.h"
#include "config.h"
#include "subsystems/drivetrain.h"
#include "subsystems/intake.h"
#include "subsystems/levers.h"
#include "units/units.hpp"

using namespace units;

// ═══════════════════════════════════════════════════════════════════
//  Global subsystem pointers (created in subsystemInit)
// ═══════════════════════════════════════════════════════════════════

inline Drivetrain* drivetrain = nullptr;
inline Intake* intake = nullptr;
inline Levers* matchLoadLever = nullptr;
inline Levers* wingLever = nullptr;
inline Levers* hoodLever = nullptr;

// ═══════════════════════════════════════════════════════════════════
//  Hardware + subsystem creation
// ═══════════════════════════════════════════════════════════════════

inline void subsystemInit() {
  // ── Drivetrain ──
  drivetrain = new Drivetrain(
      {CONFIG::LEFT_MOTOR_1, CONFIG::LEFT_MOTOR_2, CONFIG::LEFT_MOTOR_3},
      {CONFIG::RIGHT_MOTOR_1, CONFIG::RIGHT_MOTOR_2, CONFIG::RIGHT_MOTOR_3},
      CONFIG::IMU_PORT, CONFIG::LATERAL_ROTATION_PORT, CONFIG::LATERAL_SETTINGS,
      CONFIG::ANGULAR_SETTINGS);

  // ── Intake ──
  intake = new Intake(pros::Motor(CONFIG::BOTTOM_ROLLER_PORT),
                      pros::Motor(CONFIG::MIDDLE_ROLLER_PORT),
                      pros::Motor(CONFIG::TOP_ROLLER_PORT),
                      CONFIG::INTAKE_DEFAULT_SPEED);

  // ── Levers ──
  static auto matchLoadLeft =
      new pros::adi::Pneumatics(CONFIG::MATCH_LOAD_LEFT_PORT, false);
  static auto matchLoadRight =
      new pros::adi::Pneumatics(CONFIG::MATCH_LOAD_RIGHT_PORT, false);
  matchLoadLever = new Levers({matchLoadLeft, matchLoadRight});

  static auto wingPiston = new pros::adi::Pneumatics(CONFIG::WING_PORT, false);
  wingLever = new Levers({wingPiston});

  static auto hoodPiston = new pros::adi::Pneumatics(CONFIG::HOOD_PORT, false);
  hoodLever = new Levers({hoodPiston});

  // ── Register all subsystems with default commands ──
  // registerSubsystem requires a non-null default command.
  // Drivetrain default is set later in initializeController (tank drive).
  CommandScheduler::registerSubsystem(drivetrain,
                                      new RunCommand([] {}, {drivetrain}));
  CommandScheduler::registerSubsystem(intake, intake->pctCommand(0.0));
  CommandScheduler::registerSubsystem(matchLoadLever,
                                      new RunCommand([] {}, {matchLoadLever}));
  CommandScheduler::registerSubsystem(wingLever,
                                      new RunCommand([] {}, {wingLever}));
  CommandScheduler::registerSubsystem(hoodLever,
                                      new RunCommand([] {}, {hoodLever}));

  // ── Initialize sensors ──
  drivetrain->resetSensors();
  drivetrain->setStartPose(CONFIG::START_X, CONFIG::START_Y,
                           CONFIG::START_THETA);
  drivetrain->initializeLocalization(CONFIG::START_X, CONFIG::START_Y);

  // Retract all levers to known state
  matchLoadLever->retract();
  wingLever->retract();
  hoodLever->retract();
}

// ═══════════════════════════════════════════════════════════════════
//  Controller bindings (called once in initialize)
// ═══════════════════════════════════════════════════════════════════

inline void initializeController(CommandController& primary) {
  // Note: drivetrain default (tank) is registered via registerSubsystem above
  // but we can re-schedule tank on teleop start via opcontrol() if desired.

  // Intake: R2 = intake (high goal), R1 = outtake (low goal), L1 = middle
  // onTrue keeps the intake running in that mode until another mode is activated
  primary.getTrigger(pros::E_CONTROLLER_DIGITAL_R2)
      ->onTrue(new Sequence ({
        hoodLever->retractCommand(),
        intake->scoreCommand(ScoringMode::SCORE_HIGH)
      }));
  primary.getTrigger(pros::E_CONTROLLER_DIGITAL_L1)
      ->onTrue(intake->scoreCommand(ScoringMode::SCORE_LOW));
  primary.getTrigger(pros::E_CONTROLLER_DIGITAL_R1)
      ->onTrue(new Sequence ({
        hoodLever->retractCommand(),
        intake->scoreCommand(ScoringMode::SCORE_LOW)->withTimeout(300_ms),
        intake->scoreCommand(ScoringMode::SCORE_MIDDLE),
    }));
  primary.getTrigger(pros::E_CONTROLLER_DIGITAL_B)
      ->onTrue(intake->pctCommand(0.0));
  primary.getTrigger(pros::E_CONTROLLER_DIGITAL_L2)
      ->onTrue(new Sequence({
          hoodLever->extendCommand(),
          intake->scoreCommand(ScoringMode::SCORE_LOW)->withTimeout(300_ms),
          intake->scoreCommand(ScoringMode::SCORE_HIGH)
      }));

  // Levers: toggles on button press
  primary.getTrigger(pros::E_CONTROLLER_DIGITAL_UP)
      ->toggleOnTrue(matchLoadLever->toggleCommand());
  primary.getTrigger(pros::E_CONTROLLER_DIGITAL_A)
      ->toggleOnTrue(wingLever->toggleCommand());
}
