#pragma once

#include <math.h>
#include <stdint.h>

// Carries a knob along a moving position with no further help from the host, and lets a hand that
// turns the knob move that position; the knob then waits there for the host to set it going again.
// Works in positions; free of hardware so a host test can run it.
struct FollowTrack {
    // A hand has turned the knob once the shaft has travelled this far away from the command.
    // The motor only ever pulls the shaft toward the command, so lag and a held knob never count.
    // Zero never gives the position up
    float hand_rad = 0.004f;
    // The faster the command moves, the further the motor's own cogging and starts throw the shaft
    // off it: this much more travel for every rad/s, which fades once the command slows
    float hand_swing_seconds = 0.004f;
    static constexpr float SWING_FADE_SECONDS = 0.05f;
    // A shaft that sticks, as it does starting from rest, slips past the command when it lets go,
    // though never further than it was behind: that share of its recent lag is not a hand either
    static constexpr float REBOUND = 0.8f;
    static constexpr float REBOUND_FADE_SECONDS = 0.1f;
    // Once a hand is known to be on the knob, the position stays with it this closely until a
    // new Follow arrives or the knob has been left alone for this long
    float hand_fine_rad = 0.004f;
    static constexpr float HAND_FINE_SECONDS = 0.3f;
    // Closer to the command than this the shaft is on it, and its travel is not judged
    static constexpr float ON_TRACK_RAD = 0.003f;
    static constexpr float ON_TRACK_FINE_RAD = 0.001f;
    // Speed at which the command closes on a target that is far from it, and the time it takes over
    // the last of the way: arriving at full speed, or snapping onto a target a hair off, jolts the shaft
    static constexpr float CATCH_UP_RAD_PER_SEC = 6.0f;
    static constexpr float APPROACH_SECONDS = 0.04f;
    // Furthest the command leads the shaft. Times the spring gain this is the hardest the motor
    // pushes, so a knob that is held still is only pressed gently
    float max_lead_rad = 0.045f;

    bool active = false;
    float target = 0;
    float target_per_second = 0;
    float commanded = 0;
    // Smoothed speed of the command, zero while the shaft is holding it back
    float commanded_per_second = 0;
    // The command is as far ahead of the shaft as it may go
    bool held_back = false;
    // Changes whenever a hand has turned the knob; the host then takes the knob's position
    uint8_t hand_nonce = 0;

    void set(float position, float positions_per_second, float actual) {
        if (!active) {
            commanded = last_actual_ = actual;
            commanded_per_second = 0;
            away_ = 0;
            last_off_ = 0;
            swing_ = 0;
            lagged_ = 0;
        }
        active = true;
        target = position;
        target_per_second = positions_per_second;
        // From here the motor moves the shaft again, which a fine test would take for the hand
        since_hand_ = HAND_FINE_SECONDS;
    }

    void cancel() {
        active = false;
        held_back = false;
        commanded_per_second = 0;
    }

    // Moves the command on by dt seconds and returns the shaft's distance from it in radians, signed
    // like the detent error: positive when the shaft is past the command toward higher positions.
    float advance(float dt, float actual, float width_radians, bool bounded, int32_t min_position, int32_t max_position) {
        if (!active) {
            return 0;
        }
        // Without bounds nothing would ever stop a knob whose host has gone
        if (!bounded || width_radians <= 0) {
            cancel();
            return 0;
        }
        const float target_was = target;
        target = limit(target + target_per_second * dt, (float)min_position, (float)max_position);
        float along = target - target_was;

        const float moved = actual - last_actual_;
        last_actual_ = actual;
        const float off = actual - commanded;
        // A command already as far ahead as it may go is dragged along by the shaft, so the gap cannot show it
        const float widened = held_back ? fabsf(moved) : fabsf(off) - fabsf(last_off_);
        const bool fine = since_hand_ < HAND_FINE_SECONDS;
        since_hand_ = fminf(since_hand_ + dt, HAND_FINE_SECONDS);
        if (fabsf(off) * width_radians < (fine ? ON_TRACK_FINE_RAD : ON_TRACK_RAD)) {
            away_ = 0;
        } else if ((moved > 0) == (off > 0)) {
            // Only travel that widens the gap: a command closing in from behind is not the shaft fleeing
            away_ += fmaxf(0.0f, fminf(fabsf(moved), widened));
        } else {
            away_ = fmaxf(0.0f, away_ - fabsf(moved));
        }
        lagged_ -= lagged_ * fminf(1.0f, dt / REBOUND_FADE_SECONDS);
        if (fabsf(off) > fabsf(lagged_)) {
            lagged_ = off;
        }
        const float rebound = (off > 0) != (lagged_ > 0) ? REBOUND * fabsf(lagged_) * width_radians : 0.0f;
        if (hand_rad > 0 && away_ * width_radians >= (fine ? hand_fine_rad : hand_rad) + hand_swing_seconds * swing_ + rebound) {
            // Where the hand has put the knob is the position now. It waits there: only the host
            // knows when whatever is being followed has got to this place and is moving again
            away_ = 0;
            lagged_ = 0;
            since_hand_ = 0;
            hand_nonce++;
            target = commanded = limit(actual, (float)min_position, (float)max_position);
            target_per_second = 0;
            commanded_per_second = 0;
            along = 0;
        }
        last_off_ = actual - commanded;

        const float max_step = CATCH_UP_RAD_PER_SEC / width_radians * dt;
        const float step = limit(along + (target - commanded - along) * fminf(1.0f, dt / APPROACH_SECONDS), -max_step, max_step);
        const float max_lead = max_lead_rad / width_radians;
        const float before = commanded;
        const float wanted = commanded + step;
        commanded = limit(wanted, actual - max_lead, actual + max_lead);
        held_back = commanded != wanted;
        commanded_per_second += 0.02f * ((held_back ? 0.0f : step / dt) - commanded_per_second);
        swing_ = fmaxf(fabsf(commanded - before) / dt * width_radians, swing_ - swing_ * fminf(1.0f, dt / SWING_FADE_SECONDS));
        return (actual - commanded) * width_radians;
    }

    private:
        // Shaft travel away from the command since it was last on it or heading back
        float away_ = 0;
        float last_actual_ = 0;
        float last_off_ = 0;
        // Recent speed of the command in rad/s
        float swing_ = 0;
        // Furthest the shaft has lately been from the command, in positions with its sign
        float lagged_ = 0;
        float since_hand_ = HAND_FINE_SECONDS;

        static float limit(float value, float low, float high) {
            return value < low ? low : (value > high ? high : value);
        }
};
