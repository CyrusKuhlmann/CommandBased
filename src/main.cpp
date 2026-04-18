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
 * @brief Screen update loop — prints x, y, theta to the LCD at ~10 Hz.
 *
 * Uses odom or particle-filter position depending on CONFIG::USE_PARTICLE_FILTER.
 */
[[noreturn]] void screen_update_loop() {
  while (true) {
    auto start_time = pros::millis();

    auto pos = drivetrain->getPosition();
    double theta = drivetrain->getHeading();

    pros::lcd::print(0, "X: %.2f", pos(0));
    pros::lcd::print(1, "Y: %.2f", pos(1));
    pros::lcd::print(2, "Theta: %.2f", theta);
    pros::lcd::print(3, "Loc: %s",
                     CONFIG::USE_PARTICLE_FILTER ? "Particle Filter" : "Odom");
    // print raw motor encoder values for debugging
    auto left_positions = drivetrain->leftMotors.get_position_all();
    auto right_positions = drivetrain->rightMotors.get_position_all();
    pros::lcd::print(4, "Left encoders: %.2f, %.2f, %.2f", left_positions[0], left_positions[1], left_positions[2]);
    pros::lcd::print(5, "Right encoders: %.2f, %.2f, %.2f", right_positions[0], right_positions[1], right_positions[2]);

    pros::c::task_delay_until(&start_time, 100);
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

  // Start the screen update task
  pros::Task screenUpdateTask(screen_update_loop, "screen updater");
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
  // ── Clean slate ──
  // Cancel everything from a previous run (or opcontrol)
  CommandScheduler::cancelAll();

  // Free the previous auton tree if it exists
  if (autonCommand) {
    delete autonCommand;
    autonCommand = nullptr;
  }

  // Full sensor + odom + particle-filter reset to the configured start pose
  drivetrain->resetAll(CONFIG::START_X, CONFIG::START_Y, CONFIG::START_THETA);

  // Build and schedule the selected autonomous routine
  autonCommand = buildAutonCommand(selectedAuton, drivetrain, intake, matchLoadLever, wingLever, hoodLever);
  CommandScheduler::schedule(autonCommand);
}

/**
 * Runs the operator control code.
 */
void opcontrol() {
  // Cancel any running autonomous commands
  CommandScheduler::cancelAll();

  if (autonCommand) {
    delete autonCommand;
    autonCommand = nullptr;
  }

  // Schedule tank drive as the default for teleop
  CommandScheduler::schedule(drivetrain->tank(primary));
}