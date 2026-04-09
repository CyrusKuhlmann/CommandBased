#pragma once

#include "path/purePursuit.h"

/**
 * @brief Ready-to-use FollowPathParams presets for common motion profiles.
 */
namespace PursuitPreset {

// ── Standalone presets (robot stops at end) ──

inline constexpr FollowPathParams BALANCED = {
    .forwards = true,
    .maxSpeed = 30.0,
    .minSpeed = 0.0,
    .earlyExitRange = 0.0,
    .slewRate = 800.0,
    .lookahead = 5.0,
};

inline constexpr FollowPathParams FAST = {
    .forwards = true,
    .maxSpeed = 100.0,
    .minSpeed = 0.0,
    .earlyExitRange = 0.0,
    .slewRate = 1200.0,
    .lookahead = 20.0,
};

inline constexpr FollowPathParams PRECISE = {
    .forwards = true,
    .maxSpeed = 45.0,
    .minSpeed = 0.0,
    .earlyExitRange = 0.0,
    .slewRate = 600.0,
    .lookahead = 10.0,
};

inline constexpr FollowPathParams REVERSE = {
    .forwards = false,
    .maxSpeed = 70.0,
    .minSpeed = 0.0,
    .earlyExitRange = 0.0,
    .slewRate = 800.0,
    .lookahead = 15.0,
};

inline constexpr FollowPathParams REVERSE_FAST = {
    .forwards = false,
    .maxSpeed = 100.0,
    .minSpeed = 0.0,
    .earlyExitRange = 0.0,
    .slewRate = 1200.0,
    .lookahead = 20.0,
};

inline constexpr FollowPathParams REVERSE_PRECISE = {
    .forwards = false,
    .maxSpeed = 45.0,
    .minSpeed = 0.0,
    .earlyExitRange = 0.0,
    .slewRate = 600.0,
    .lookahead = 10.0,
};

// ── Motion-chaining presets (robot keeps rolling) ──

inline constexpr FollowPathParams CHAIN = {
    .forwards = true,
    .maxSpeed = 70.0,
    .minSpeed = 20.0,
    .earlyExitRange = 3.0,
    .slewRate = 800.0,
    .lookahead = 15.0,
};

inline constexpr FollowPathParams CHAIN_FAST = {
    .forwards = true,
    .maxSpeed = 100.0,
    .minSpeed = 30.0,
    .earlyExitRange = 4.0,
    .slewRate = 1200.0,
    .lookahead = 20.0,
};

inline constexpr FollowPathParams CHAIN_PRECISE = {
    .forwards = true,
    .maxSpeed = 45.0,
    .minSpeed = 15.0,
    .earlyExitRange = 2.0,
    .slewRate = 600.0,
    .lookahead = 10.0,
};

inline constexpr FollowPathParams CHAIN_REVERSE = {
    .forwards = false,
    .maxSpeed = 70.0,
    .minSpeed = 20.0,
    .earlyExitRange = 3.0,
    .slewRate = 800.0,
    .lookahead = 15.0,
};

}  // namespace PursuitPreset
