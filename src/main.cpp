#include "main.h"

#include "api.h"
#include "commands/autons/autonCommands.h"
#include "subsystems/subsystems.h"

using namespace units;

CommandController primary(pros::E_CONTROLLER_MASTER);

// ── Selected autonomous (change before match or via LCD selector) ──
Auton selectedAuton = Auton::RIGHT;
Command* autonCommand = nullptr;

/**
 * @brief Scheduler loop running at 100 Hz (10 ms).
 */
[[noreturn]] void update_loop() {
  while (true) {
    auto start_time = pros::millis();
    CommandScheduler::run();
    pros::c::task_delay_until(&start_time, 10);
  }
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 */
void initialize() {
  pros::lcd::initialize();

  // Create all subsystems and register with scheduler
  subsystemInit();

  // Bind controller buttons to commands
  initializeController(primary);

  // Start the command scheduler task
  pros::Task commandSchedulerTask(update_loop, "command scheduler");
}

/**
 * Runs while the robot is disabled.
 */
void disabled() {}

/**
 * Runs after initialize(), before autonomous when connected to
 * Field Management System or Competition Switch.
 */
void competition_initialize() {}

/**
 * Runs the user autonomous code.
 */
void autonomous() {
  autonCommand = buildAutonCommand(selectedAuton, drivetrain, intake,
                                   matchLoadLever, wingLever, hoodLever);
  CommandScheduler::schedule(autonCommand);
}

/**
 * Runs the operator control code.
 */
void opcontrol() {
  if (autonCommand) autonCommand->cancel();
  // Schedule tank drive as the default for teleop
  CommandScheduler::schedule(drivetrain->tank(primary));
}