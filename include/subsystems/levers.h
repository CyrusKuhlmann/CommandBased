#pragma once

#include <initializer_list>
#include <vector>

#include "api.h"
#include "command/instantCommand.h"
#include "command/runCommand.h"
#include "command/subsystem.h"

/**
 * @brief Subsystem wrapping one or more pneumatic pistons that move in unison.
 *
 * Adapted from pros-sim Lever class to fit the command architecture.
 */
class Levers : public Subsystem {
 private:
  std::vector<pros::adi::Pneumatics*> pistons;
  bool extended = false;

 public:
  explicit Levers(std::initializer_list<pros::adi::Pneumatics*> piston_list)
      : pistons(piston_list) {}

  explicit Levers(std::vector<pros::adi::Pneumatics*> piston_list)
      : pistons(std::move(piston_list)) {}

  void periodic() override {
    // Pneumatics have no continuous feedback — nothing to poll
  }

  // ── Direct mutation methods (called by commands) ──

  void extend() {
    for (auto* p : pistons) {
      if (p) p->set_value(true);
    }
    extended = true;
  }

  void retract() {
    for (auto* p : pistons) {
      if (p) p->set_value(false);
    }
    extended = false;
  }

  void toggle() {
    if (extended)
      retract();
    else
      extend();
  }

  [[nodiscard]] bool getState() const { return extended; }

  // ── Command factories ──

  InstantCommand* extendCommand() {
    return new InstantCommand([this]() { extend(); }, {});
  }

  InstantCommand* retractCommand() {
    return new InstantCommand([this]() { retract(); }, {});
  }

  InstantCommand* toggleCommand() {
    return new InstantCommand([this]() { toggle(); }, {});
  }

  RunCommand* levelCommand(bool value) {
    return new RunCommand(
        [this, value]() {
          if (value)
            extend();
          else
            retract();
        },
        {this});
  }

  ~Levers() override = default;
};