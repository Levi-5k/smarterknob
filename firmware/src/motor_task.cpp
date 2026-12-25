#include <SimpleFOC.h>

#include "motor_task.h"
#include "follow.h"
#if SENSOR_MT6701
#include "mt6701_sensor.h"
#elif SENSOR_TLV
#include "tlv_sensor.h"
#elif SENSOR_MAQ430
#include "maq430_sensor.h"
#endif

#include "motors/motor_config.h"
#include "util.h"

static const uint32_t FOC_LOOP_PERIOD_US = 200; // 5 kHz motor/FOC loop on dedicated Core 1
static const uint32_t VELOCITY_SAMPLE_PERIOD_US = 1000; // 1 kHz window to prevent 14-bit quantization noise

static const float DEAD_ZONE_DETENT_PERCENT = 0.2f;
static const float DEAD_ZONE_RAD = 1.0f * _PI / 180;

static const float IDLE_VELOCITY_EWMA_ALPHA = 0.0002f;
static const float IDLE_VELOCITY_RAD_PER_SEC = 0.05f;
static const uint32_t IDLE_CORRECTION_DELAY_MILLIS = 500;
static const float IDLE_CORRECTION_MAX_ANGLE_RAD = 5 * PI / 180;
static const float IDLE_CORRECTION_RATE_ALPHA = 0.0001f;

static const float INERTIA_VELOCITY_LPF_ALPHA = 0.2f;
static const float DETENT_SCALE_SLEW_ALPHA = 0.04f;
static const float INERTIA_KICK_SMOOTH_RAD_PER_SEC = 2.2f;
static const float INERTIA_KICK_DETENT_RAD_PER_SEC = 5.5f;
static const float INERTIA_STOP_RAD_PER_SEC = 0.7f;
static const float DEFAULT_DETENT_FADE_RAD_PER_SEC = 6.5f;
static const float DEFAULT_DETENT_SPEED_CURVE = 2.0f;
// Highest speed the feedforward below can ask for inside a 3V limit
static const float INERTIA_MAX_RAD_PER_SEC = 70.0f;
static const float RUNAWAY_RAD_PER_SEC = 1.5f * INERTIA_MAX_RAD_PER_SEC;
// Must stay below the motor's real back-EMF so the drive alone can never outrun the flywheel
static const float INERTIA_BEMF_V_PER_RAD_S = 0.04f;
static const float INERTIA_COULOMB_VOLTS = 0.08f;
// Higher than the back-EMF constant makes the rotor hunt around the target speed
static const float INERTIA_FOLLOW_V_PER_RAD_S = 0.04f;
static const uint32_t INERTIA_GRAB_DETECT_MILLIS = 25;
static const uint32_t INERTIA_BOOST_DETECT_MILLIS = 40;
static const uint32_t ENDSTOP_REARM_LOCKOUT_MILLIS = 80;
// Slower than any rebound that could reach a kick speed
static const float ENDSTOP_IMPACT_RAD_PER_SEC = 1.5f;
static const uint32_t ENDSTOP_STEP_DEBOUNCE_MS = 40;
static const float MAX_STABLE_SPRING_P = 65.0f; // Nyquist-safe ceiling on 5V gimbal motor without phase-lag limit cycles

// What drives the knob along while following. Bench test 0 overwrites these, in this order, at run time
struct FollowTuning {
    // Spring toward the commanded position, as the strength of a wide detent. Softer, the motor's cogging
    // overpowers it at slow speeds and the shaft leaps; stiffer, the loop's delay makes it ring at 105 Hz
    float strength = 3.5f;
    // Volts per rad/s of change in the error. More than about 0.1 is unstable
    float derivative = 0.06f;
    // Volts per radian of error per second, the most it may build up, and the most error it counts.
    // Friction and cogging take 0.2 to 0.7 V; this carries them so the spring only has to steer
    float integral = 1000.0f;
    float integral_max = 0.6f;
    float integral_reach = 0.004f;
    // How many times faster the integral lets go than it builds, once it pushes the shaft away from the command
    float integral_release = 5.0f;
    float max_lead = 0.045f;
    float hand = 0.004f;
    float hand_fine = 0.004f;
    float hand_swing = 0.004f;
    // Share of the saved cogging map added to the drive while following
    float cogging = 0.6f;
};
static const size_t FOLLOW_TUNING_COUNT = sizeof(FollowTuning) / sizeof(float);
// A command slower than this is standing still, and the integral lets go
static const float FOLLOW_MOVING_RAD_PER_SEC = 0.005f;
static const float FOLLOW_INTEGRAL_FADE_SECONDS = 0.05f;
static const float FOLLOW_COGGING_RAMP_SECONDS = 0.2f;
static const uint32_t FOLLOW_REPORT_MILLIS = 1000;
// Shaft error in 0.1 mrad, drive in mV, speed in 0.01 rad/s
static const size_t FOLLOW_TRACE_SAMPLES = 256;
static const size_t FOLLOW_TRACE_PER_LINE = 16;
static int16_t follow_trace[FOLLOW_TRACE_SAMPLES][3];

static const size_t COGGING_BINS = 256;
static const size_t COGGING_PER_LINE = 16;
static const float COGGING_SPEED_RAD_PER_SEC = 0.2f;
static const float COGGING_WARMUP_RAD = 0.8f;
static const float COGGING_WIDTH_RAD = 1.6f * _PI / 180.0f;
static const float COGGING_UNIT_VOLTS = 0.005f;
enum class CoggingState : uint8_t { IDLE, WARMUP_FWD, RECORD_FWD, WARMUP_REV, RECORD_REV, DUMP };
static float cogging_sum[2][COGGING_BINS];
static uint16_t cogging_count[2][COGGING_BINS];
static int8_t cogging_table[COGGING_BINS];
static bool cogging_table_valid = false;

static float coggingVolts(float shaft_angle) {
    if (!cogging_table_valid) {
        return 0.0f;
    }
    float wrapped = fmodf(shaft_angle, _2PI);
    if (wrapped < 0.0f) {
        wrapped += _2PI;
    }
    float pos = wrapped * (COGGING_BINS / _2PI) - 0.5f;
    if (pos < 0.0f) {
        pos += COGGING_BINS;
    }
    const int b0 = (int)pos & (COGGING_BINS - 1);
    const int b1 = (b0 + 1) & (COGGING_BINS - 1);
    const float frac = pos - (int)pos;
    return (cogging_table[b0] + frac * (cogging_table[b1] - cogging_table[b0])) * COGGING_UNIT_VOLTS;
}

static void finalizeCoggingSweep(float sum[COGGING_BINS], const uint16_t count[COGGING_BINS]) {
    for (size_t b = 0; b < COGGING_BINS; b++) {
        sum[b] = count[b] ? sum[b] / count[b] : 0.0f;
    }
    for (size_t b = 0; b < COGGING_BINS; b++) {
        if (count[b] != 0) continue;
        size_t prev = (b + COGGING_BINS - 1) & (COGGING_BINS - 1);
        size_t dist_prev = 1;
        while (dist_prev < COGGING_BINS && count[prev] == 0) {
            prev = (prev + COGGING_BINS - 1) & (COGGING_BINS - 1);
            dist_prev++;
        }
        size_t next = (b + 1) & (COGGING_BINS - 1);
        size_t dist_next = 1;
        while (dist_next < COGGING_BINS && count[next] == 0) {
            next = (next + 1) & (COGGING_BINS - 1);
            dist_next++;
        }
        if (dist_prev < COGGING_BINS) {
            sum[b] = (sum[prev] * dist_next + sum[next] * dist_prev) / (dist_prev + dist_next);
        }
    }
}

// Passive micro-vibration detection (reduces spring gain + widens deadzone when buzzing; never injects delayed velocity)
static const float VIB_BARELY_MOVING_RAD_PER_SEC = 1.2f;
static const float VIB_ANG_FAST_ALPHA = 0.30f;
static const float VIB_ANG_SLOW_ALPHA = 0.008f;
static const float VIB_VEL_NET_ALPHA = 0.04f;
static const float VIB_MIN_ANG_OSC_RAD = 0.0014f;
static const float VIB_MIN_VEL_OSC_RAD_PER_SEC = 0.65f;
static const float VIB_MAX_GAIN_REDUCTION = 0.75f;


MotorTask::MotorTask(const uint8_t task_core, Configuration& configuration) : Task("Motor", 8192, 1, task_core), configuration_(configuration) {
    queue_ = xQueueCreate(5, sizeof(Command));
    assert(queue_ != NULL);
}

MotorTask::~MotorTask() {}


#if SENSOR_TLV
    TlvSensor encoder = TlvSensor();
#elif SENSOR_MT6701
    MT6701Sensor encoder = MT6701Sensor();
#elif SENSOR_MAQ430
    MagneticSensorSPI encoder = MagneticSensorSPI(MAQ430_SPI, PIN_MAQ_SS);
#endif

#if MT6701_I2C
[[noreturn]] static void stopMotorForEncoderFault() {
    digitalWrite(PIN_DRIVER_EN, LOW);
    digitalWrite(PIN_DRIVER_SLEEP, LOW);
    digitalWrite(PIN_DRIVER_RESET, LOW);
    Serial.println("MT6701 I2C fault: motor driver disabled; reboot required");
    for (;;) {
        delay(1000);
    }
}
#endif

void MotorTask::run() {

    #ifdef PIN_MOTOR_VSENSE
    pinMode(PIN_MOTOR_VSENSE, INPUT);
    #endif
    #ifdef PIN_DRIVER_SLEEP
    pinMode(PIN_DRIVER_SLEEP, OUTPUT);
    digitalWrite(PIN_DRIVER_SLEEP, LOW);
    #endif
    #ifdef PIN_DRIVER_RESET
    pinMode(PIN_DRIVER_RESET, OUTPUT);
    digitalWrite(PIN_DRIVER_RESET, LOW);
    #endif
    #if MT6701_I2C
    pinMode(PIN_DRIVER_EN, OUTPUT);
    digitalWrite(PIN_DRIVER_EN, LOW);
    encoder.init(stopMotorForEncoderFault);
    Serial.println("MT6701 I2C angle read OK");
    #endif

    driver.voltage_power_supply = SK_MOTOR_SUPPLY_VOLTS;
    driver.init();

    #ifdef PIN_DRIVER_SLEEP
    digitalWrite(PIN_DRIVER_SLEEP, HIGH);
    delay(10);
    #endif
    #ifdef PIN_DRIVER_RESET
    digitalWrite(PIN_DRIVER_RESET, HIGH);
    #endif

    #if SENSOR_TLV
    encoder.init(&Wire, false);
    #elif SENSOR_MT6701 && !MT6701_I2C
    encoder.init();
    #elif SENSOR_MAQ430
    SPIClass* spi = new SPIClass(HSPI);
    spi->begin(PIN_MAQ_SCK, PIN_MAQ_MISO, PIN_MAQ_MOSI, PIN_MAQ_SS);
    encoder.init(spi);
    #endif

    motor.linkDriver(&driver);

    motor.controller = MotionControlType::torque;
    motor.modulation_centered = false;
    motor.voltage_limit = FOC_VOLTAGE_LIMIT;
    motor.velocity_limit = 10000;
    motor.linkSensor(&encoder);

    // Not actually using the velocity loop built into SimpleFOC; but I'm using those PID variables
    // to run PID for torque (and SimpleFOC studio supports updating them easily over serial for tuning)
    motor.PID_velocity.P = FOC_PID_P;
    motor.PID_velocity.I = FOC_PID_I;
    motor.PID_velocity.D = FOC_PID_D;
    motor.PID_velocity.output_ramp = FOC_PID_OUTPUT_RAMP;
    motor.PID_velocity.limit = FOC_PID_LIMIT;

    #ifdef FOC_LPF
    motor.LPF_angle.Tf = FOC_LPF;
    #endif

    motor.init();

    encoder.update();
    delay(10);

    PB_PersistentConfiguration c = configuration_.get();
    if (c.cogging.size == COGGING_BINS) {
        memcpy(cogging_table, c.cogging.bytes, COGGING_BINS);
        cogging_table_valid = true;
    }
    motor.pole_pairs = c.motor.calibrated ? c.motor.pole_pairs : 7;
    motor.initFOC(c.motor.zero_electrical_offset, c.motor.direction_cw ? Direction::CW : Direction::CCW);

    motor.monitor_downsample = 0; // disable monitor at first - optional

    // disableCore0WDT();

    bool invert_rotation = SK_INVERT_ROTATION != 0;
    float rotation_sign = invert_rotation ? -1.0f : 1.0f;

    float current_detent_center = rotation_sign * motor.shaftAngle();
    PB_SmartKnobConfig config = {
        .position = 0,
        .sub_position_unit = 0,
        .position_nonce = 0,
        .min_position = 0,
        .max_position = 1,
        .position_width_radians = 60 * _PI / 180,
        .detent_strength_unit = 0,
    };
    int32_t current_position = 0;
    float latest_sub_position_unit = 0;
    FollowTrack follow_track;
    FollowTuning follow_tuning;
    float follow_integral = 0;
    float follow_cogging_scale = 0;
    uint8_t follow_integral_nonce = 0;
    float follow_last_error = 0;
    // A trace waits out its delay once following starts, fills, then goes out a line at a time
    bool trace_armed = false;
    float trace_wait_seconds = 0;
    float trace_seconds = 0;
    uint32_t trace_every = 1;
    uint32_t trace_skipped = 0;
    size_t trace_count = 0;
    size_t trace_sent = 0;
    uint32_t trace_sent_ms = 0;
    CoggingState cogging_state = CoggingState::IDLE;
    float cogging_speed = COGGING_SPEED_RAD_PER_SEC;
    float cogging_origin = 0;
    float cogging_phase_start = 0;
    uint32_t cogging_phase_ms = 0;
    size_t cogging_sent = 0;
    uint32_t cogging_sent_ms = 0;
    uint16_t cogging_min_samples = 0;
    uint16_t cogging_empty_bins = 0;
    bool cogging_saved = false;
    // How well the knob followed over the last report period
    uint32_t follow_report_ms = 0;
    uint32_t follow_loops = 0;
    uint32_t follow_held_loops = 0;
    float follow_error_sum = 0;
    float follow_error_max = 0;
    float follow_torque_sum = 0;
    float follow_vib_max = 0;
    // Slowest and fastest 20 ms of it
    float follow_speed_min = 0;
    float follow_speed_max = 0;
    uint32_t follow_window_ms = 0;
    float follow_window_position = 0;
    uint8_t follow_reported_nonce = 0;
    float follow_reported_position = 0;
    // The same over the whole time the knob has been following
    uint32_t follow_run_seconds = 0;
    uint32_t follow_run_hands = 0;
    float follow_run_vib_sum = 0;

    float idle_check_velocity_ewma = 0;
    uint32_t last_idle_start = 0;
    uint32_t last_publish = 0;

    float virtual_velocity = 0.0f;
    float velocity_lpf = 0.0f;
    float detent_scale_lpf = 1.0f;
    float windowed_velocity = 0.0f;
    float prev_vel_angle = current_detent_center;
    float prev_travel_angle = current_detent_center;
    float monotonic_travel = 0.0f;
    int32_t consecutive_detent_steps = 0;
    uint32_t last_vel_sample_us = micros();
    bool inertia_rearm_ready = true;
    bool inertia_hand_driven = false;
    uint32_t grab_detect_start_ms = 0;
    uint32_t boost_detect_start_ms = 0;
    uint32_t last_oob_ms = 0;
    uint32_t last_endstop_impact_ms = 0;
    uint32_t last_coast_stop_ms = 0;

    float vib_ang_fast = current_detent_center;
    float vib_ang_slow = current_detent_center;
    float vib_vel_net = 0.0f;
    float vib_level = 0.0f;
    int8_t vib_prev_osc_sign = 0;
    uint32_t vib_last_flip_us = 0;

    uint32_t last_loop_us = micros();
    float configured_pid_d = 0.0f;
    bool telemetry_enabled = false;
    uint32_t last_telemetry_ms = 0;

    while (1) {
        uint32_t loop_start_us = micros();
        motor.loopFOC();

        // Check queue for pending requests from other tasks
        Command command;
        if (xQueueReceive(queue_, &command, 0) == pdTRUE) {
            switch (command.command_type) {
                case CommandType::CALIBRATE:
                    cogging_state = CoggingState::IDLE;
                    follow_track.hand_rad = follow_tuning.hand;
                    virtual_velocity = 0.0f;
                    velocity_lpf = 0.0f;
                    windowed_velocity = 0.0f;
                    monotonic_travel = 0.0f;
                    consecutive_detent_steps = 0;
                    inertia_rearm_ready = true;
                    inertia_hand_driven = false;
                    grab_detect_start_ms = 0;
                    boost_detect_start_ms = 0;
                    last_oob_ms = 0;
                    last_endstop_impact_ms = 0;
                    last_coast_stop_ms = 0;
                    follow_track.cancel();
                    calibrate();
                    last_loop_us = micros();
                    last_vel_sample_us = last_loop_us;
                    prev_vel_angle = rotation_sign * motor.shaftAngle();
                    prev_travel_angle = prev_vel_angle;
                    break;
                case CommandType::CONFIG: {
                    // Check new config for validity
                    PB_SmartKnobConfig& new_config = command.data.config;
                    if (new_config.detent_strength_unit < 0) {
                        log("Ignoring invalid config: detent_strength_unit cannot be negative");
                        break;
                    }
                    if (new_config.endstop_strength_unit < 0) {
                        log("Ignoring invalid config: endstop_strength_unit cannot be negative");
                        break;
                    }
                    if (new_config.snap_point < 0.5) {
                        log("Ignoring invalid config: snap_point must be >= 0.5 for stability");
                        break;
                    }
                    if (new_config.detent_positions_count > COUNT_OF(new_config.detent_positions)) {
                        log("Ignoring invalid config: detent_positions_count is too large");
                        break;
                    }
                    if (new_config.snap_point_bias < 0) {
                        log("Ignoring invalid config: snap_point_bias cannot be negative or there is risk of instability");
                        break;
                    }
                    if (new_config.inertia_unit < 0) {
                        log("Ignoring invalid config: inertia_unit cannot be negative");
                        break;
                    }
                    if (new_config.detent_fade_speed_rad_per_sec < 0) {
                        log("Ignoring invalid config: detent_fade_speed_rad_per_sec cannot be negative");
                        break;
                    }

                    // Only zero momentum when switching modes or explicitly updating position, not when live-tuning curve params
                    bool mode_or_pos_changed = (strcmp(new_config.text, config.text) != 0)
                        || (new_config.position != config.position)
                        || (new_config.sub_position_unit != config.sub_position_unit)
                        || (new_config.position_nonce != config.position_nonce);
                    if (mode_or_pos_changed) {
                        virtual_velocity = 0.0f;
                        detent_scale_lpf = 1.0f;
                        monotonic_travel = 0.0f;
                        consecutive_detent_steps = 0;
                        inertia_rearm_ready = true;
                        inertia_hand_driven = false;
                        grab_detect_start_ms = 0;
                        boost_detect_start_ms = 0;
                        last_oob_ms = 0;
                        last_endstop_impact_ms = 0;
                        last_coast_stop_ms = 0;
                        vib_level = 0.0f;
                        vib_prev_osc_sign = 0;
                        cogging_state = CoggingState::IDLE;
                        follow_track.hand_rad = follow_tuning.hand;
                        follow_track.cancel();
                    }

                    // Change haptic input mode
                    bool position_updated = false;
                    if (new_config.position != config.position
                            || new_config.sub_position_unit != config.sub_position_unit
                            || new_config.position_nonce != config.position_nonce) {
                        log("applying position change");
                        current_position = new_config.position;
                        position_updated = true;
                    }

                    if (new_config.min_position <= new_config.max_position) {
                        // Only check bounds if min/max indicate bounds are active (min >= max)
                        if (current_position < new_config.min_position) {
                            current_position = new_config.min_position;
                            log("adjusting position to min");
                        } else if (current_position > new_config.max_position) {
                            current_position = new_config.max_position;
                            log("adjusting position to max");
                        }
                    }

                    if (position_updated || new_config.position_width_radians != config.position_width_radians) {
                        log("adjusting detent center");
                        float new_sub_position = position_updated ? new_config.sub_position_unit : latest_sub_position_unit;
                        float shaft_angle = rotation_sign * motor.shaftAngle();
                        current_detent_center = shaft_angle + new_sub_position * new_config.position_width_radians;
                    }
                    config = new_config;
                    log("Got new config");

                    const float derivative_lower_strength = config.detent_strength_unit * 0.08f;
                    const float derivative_upper_strength = config.detent_strength_unit * 0.02f;
                    const float derivative_position_width_lower = radians(3);
                    const float derivative_position_width_upper = radians(8);
                    const float raw = derivative_lower_strength + (derivative_upper_strength - derivative_lower_strength)/(derivative_position_width_upper - derivative_position_width_lower)*(config.position_width_radians - derivative_position_width_lower);
                    configured_pid_d = config.detent_positions_count > 0 ? 0.0f : CLAMP(
                        raw,
                        min(derivative_lower_strength, derivative_upper_strength),
                        max(derivative_lower_strength, derivative_upper_strength)
                    );
                    motor.PID_velocity.D = configured_pid_d;
                    break;
                }
                case CommandType::HAPTIC: {
                    // Play a hardcoded haptic "click"
                    virtual_velocity = 0.0f;
                    grab_detect_start_ms = 0;
                    float strength = command.data.haptic.press ? FOC_VOLTAGE_LIMIT : (FOC_VOLTAGE_LIMIT * 0.5f);
                    motor.move(strength);
                    for (uint8_t i = 0; i < 15; i++) {
                        motor.loopFOC();
                        delayMicroseconds(200);
                    }
                    motor.move(-strength);
                    for (uint8_t i = 0; i < 15; i++) {
                        motor.loopFOC();
                        delayMicroseconds(200);
                    }
                    motor.move(0);
                    motor.loopFOC();
                    last_loop_us = micros();
                    last_vel_sample_us = last_loop_us;
                    prev_vel_angle = rotation_sign * motor.shaftAngle();
                    prev_travel_angle = prev_vel_angle;
                    monotonic_travel = 0.0f;
                    consecutive_detent_steps = 0;
                    break;
                }
                case CommandType::FOLLOW: {
                    if (cogging_state != CoggingState::IDLE) {
                        cogging_state = CoggingState::IDLE;
                        follow_track.hand_rad = follow_tuning.hand;
                    }
                    if (command.data.follow.cancel) {
                        follow_track.cancel();
                    } else {
                        follow_track.set(command.data.follow.position, command.data.follow.positions_per_second,
                            current_position + latest_sub_position_unit);
                    }
                    break;
                }
                case CommandType::BENCH: {
                    const PB_Bench& bench = command.data.bench;
                    if (bench.test == 0) {
                        float* fields = reinterpret_cast<float*>(&follow_tuning);
                        for (size_t i = 0; i < bench.values_count && i < FOLLOW_TUNING_COUNT; i++) {
                            fields[i] = bench.values[i];
                        }
                        follow_track.max_lead_rad = follow_tuning.max_lead;
                        if (cogging_state == CoggingState::IDLE || cogging_state == CoggingState::DUMP) {
                            follow_track.hand_rad = follow_tuning.hand;
                        }
                        follow_track.hand_fine_rad = follow_tuning.hand_fine;
                        follow_track.hand_swing_seconds = follow_tuning.hand_swing;
                        snprintf(report_buf_, sizeof(report_buf_), "bench tune %.2f %.3f %.0f %.2f %.4f %.1f %.3f %.4f %.4f %.4f %.2f",
                            follow_tuning.strength, follow_tuning.derivative, follow_tuning.integral, follow_tuning.integral_max,
                            follow_tuning.integral_reach, follow_tuning.integral_release, follow_tuning.max_lead,
                            follow_tuning.hand, follow_tuning.hand_fine, follow_tuning.hand_swing, follow_tuning.cogging);
                        log(report_buf_);
                    } else if (bench.test == 1) {
                        follow_track.cancel();
                        virtual_velocity = 0.0f;
                        benchFriction(bench.values_count > 0 ? bench.values[0] : 1.0f);
                        // The shaft is somewhere else now; the position it had stays, at the new angle
                        last_loop_us = micros();
                        last_vel_sample_us = last_loop_us;
                        prev_vel_angle = rotation_sign * motor.shaftAngle();
                        prev_travel_angle = prev_vel_angle;
                        vib_ang_fast = prev_vel_angle;
                        vib_ang_slow = prev_vel_angle;
                        current_detent_center = prev_vel_angle + latest_sub_position_unit * config.position_width_radians;
                    } else if (bench.test == 2) {
                        trace_armed = true;
                        trace_wait_seconds = bench.values_count > 0 ? bench.values[0] : 0;
                        trace_seconds = 0;
                        trace_every = bench.values_count > 1 && bench.values[1] >= 1 ? (uint32_t)bench.values[1] : 1;
                        trace_skipped = 0;
                        trace_count = 0;
                        trace_sent = 0;
                    } else if (bench.test == 3) {
                        cogging_speed = bench.values_count > 0 && bench.values[0] > 0.02f
                            ? CLAMP<float>(bench.values[0], 0.05f, 2.0f)
                            : COGGING_SPEED_RAD_PER_SEC;
                        memset(cogging_sum, 0, sizeof(cogging_sum));
                        memset(cogging_count, 0, sizeof(cogging_count));
                        virtual_velocity = 0.0f;
                        inertia_hand_driven = false;
                        follow_integral = 0;
                        follow_last_error = 0;
                        cogging_origin = rotation_sign * motor.shaftAngle();
                        cogging_phase_start = cogging_origin;
                        cogging_phase_ms = millis();
                        follow_track.cancel();
                        follow_track.hand_rad = 0.0f;
                        follow_track.set(2000.0f, -cogging_speed / COGGING_WIDTH_RAD, 2000.0f);
                        cogging_state = CoggingState::WARMUP_FWD;
                        log("bench cog start");
                    }
                    break;
                }
                case CommandType::TOGGLE_INVERT: {
                    invert_rotation = !invert_rotation;
                    rotation_sign = invert_rotation ? -1.0f : 1.0f;
                    follow_track.cancel();
                    virtual_velocity = 0.0f;
                    velocity_lpf = 0.0f;
                    windowed_velocity = 0.0f;
                    monotonic_travel = 0.0f;
                    consecutive_detent_steps = 0;
                    inertia_rearm_ready = true;
                    inertia_hand_driven = false;
                    grab_detect_start_ms = 0;
                    last_coast_stop_ms = 0;
                    float fresh_angle = rotation_sign * motor.shaftAngle();
                    prev_vel_angle = fresh_angle;
                    prev_travel_angle = fresh_angle;
                    vib_ang_fast = fresh_angle;
                    vib_ang_slow = fresh_angle;
                    vib_vel_net = 0.0f;
                    vib_level = 0.0f;
                    vib_prev_osc_sign = 0;
                    last_vel_sample_us = micros();
                    current_detent_center = fresh_angle + latest_sub_position_unit * config.position_width_radians;
                    snprintf(buf_, sizeof(buf_), "Rotation inverted: %s", invert_rotation ? "ON" : "OFF");
                    log(buf_);
                    break;
                }
                case CommandType::TOGGLE_TELEMETRY: {
                    telemetry_enabled = !telemetry_enabled;
                    last_telemetry_ms = 0;
                    snprintf(buf_, sizeof(buf_), "Telemetry: %s", telemetry_enabled ? "ON" : "OFF");
                    log(buf_);
                    break;
                }
                case CommandType::SUSPEND: {
                    // Flash writes stall this core, which would freeze the PWM outputs and fail encoder reads
                    motor.disable();
                    for (;;) {
                        xQueueReceive(queue_, &command, portMAX_DELAY);
                    }
                }
            }
        }

        uint32_t now_us = micros();
        float dt = (now_us - last_loop_us) * 1e-6f;
        last_loop_us = now_us;
        if (dt <= 0.0f || dt > 0.05f) {
            dt = 0.0002f;
        }

        // Read fresh zero-lag shaft angle right after motor.loopFOC() updated the sensor
        float shaft_angle = rotation_sign * motor.shaftAngle();
        vib_ang_fast += VIB_ANG_FAST_ALPHA * (shaft_angle - vib_ang_fast);
        vib_ang_slow += VIB_ANG_SLOW_ALPHA * (shaft_angle - vib_ang_slow);
        float ang_osc = vib_ang_fast - vib_ang_slow;

        uint32_t vel_elapsed_us = now_us - last_vel_sample_us;
        if (vel_elapsed_us >= VELOCITY_SAMPLE_PERIOD_US) {
            windowed_velocity = (shaft_angle - prev_vel_angle) / (vel_elapsed_us * 1e-6f);
            prev_vel_angle = shaft_angle;
            last_vel_sample_us = now_us;
            velocity_lpf += INERTIA_VELOCITY_LPF_ALPHA * (windowed_velocity - velocity_lpf);
            vib_vel_net += VIB_VEL_NET_ALPHA * (windowed_velocity - vib_vel_net);

            // Track continuous monotonic one-way travel so a single-detent spring snap never unlocks flywheel/fade
            float d_travel = shaft_angle - prev_travel_angle;
            prev_travel_angle = shaft_angle;
            if (monotonic_travel * d_travel < -1e-5f) {
                monotonic_travel = d_travel;
                consecutive_detent_steps = 0;
            } else {
                monotonic_travel += d_travel;
            }
            if (fabsf(velocity_lpf) < 0.8f) {
                monotonic_travel *= 0.85f;
                if (fabsf(velocity_lpf) < 0.4f) {
                    consecutive_detent_steps = 0;
                }
            }
        }
        float shaft_velocity = windowed_velocity;
        float vel_osc = windowed_velocity - vib_vel_net;

        // Detect sustained mechanical vibration/buzz when the knob is barely moving overall
        bool barely_moving = fabsf(vib_vel_net) < VIB_BARELY_MOVING_RAD_PER_SEC && virtual_velocity == 0.0f;
        if (barely_moving && fabsf(ang_osc) > VIB_MIN_ANG_OSC_RAD && fabsf(vel_osc) > VIB_MIN_VEL_OSC_RAD_PER_SEC) {
            int8_t osc_sign = (vel_osc > 0.0f) ? 1 : -1;
            if (vib_prev_osc_sign != 0 && osc_sign != vib_prev_osc_sign) {
                uint32_t flip_gap_us = now_us - vib_last_flip_us;
                // Half-cycle between 1.2 ms and 50 ms corresponds to ~10 Hz - 415 Hz mechanical buzz
                if (flip_gap_us >= 1200 && flip_gap_us <= 50000) {
                    float step_boost = 0.28f * CLAMP<float>(fabsf(vel_osc) / 0.8f, 0.2f, 2.0f);
                    vib_level = CLAMP<float>(vib_level + step_boost, 0.0f, 1.0f);
                }
                vib_last_flip_us = now_us;
            } else if (vib_prev_osc_sign == 0) {
                vib_last_flip_us = now_us;
            }
            vib_prev_osc_sign = osc_sign;
        }

        if (!barely_moving) {
            vib_level *= 0.96f; // Restore 100% crispness within ~10 ms as soon as user turns the knob
            vib_prev_osc_sign = 0;
        } else {
            vib_level *= 0.9993f; // ~285 ms smooth recovery once vibration stops
            if (vib_level < 0.005f) {
                vib_level = 0.0f;
            }
        }

        // If we are not moving and we're close to the center (but not exactly there), slowly adjust the centerpoint to match the current position
        uint32_t now_ms = millis();
        idle_check_velocity_ewma = shaft_velocity * IDLE_VELOCITY_EWMA_ALPHA + idle_check_velocity_ewma * (1 - IDLE_VELOCITY_EWMA_ALPHA);
        // A followed knob is moved on purpose, slowly at times; re-centring would shift its positions under it
        if (fabsf(idle_check_velocity_ewma) > IDLE_VELOCITY_RAD_PER_SEC || virtual_velocity != 0.0f || follow_track.active) {
            last_idle_start = 0;
        } else {
            if (last_idle_start == 0) {
                last_idle_start = now_ms;
            }
        }
        if (last_idle_start > 0 && now_ms - last_idle_start > IDLE_CORRECTION_DELAY_MILLIS && fabsf(shaft_angle - current_detent_center) < IDLE_CORRECTION_MAX_ANGLE_RAD) {
            current_detent_center = shaft_angle * IDLE_CORRECTION_RATE_ALPHA + current_detent_center * (1 - IDLE_CORRECTION_RATE_ALPHA);
        }

        const bool cogging_active = cogging_state != CoggingState::IDLE && cogging_state != CoggingState::DUMP;
        if (cogging_active) {
            // Keep the host's position untouched while the bench sweep turns the shaft
            current_detent_center = shaft_angle + latest_sub_position_unit * config.position_width_radians;
        }

        // Check where we are relative to the current nearest detent; update our position if we've moved far enough to snap to another detent
        float angle_to_detent_center = shaft_angle - current_detent_center;

        float snap_point_radians = config.position_width_radians * config.snap_point;
        float bias_radians = config.position_width_radians * config.snap_point_bias;
        float snap_point_radians_decrease = snap_point_radians + (current_position <= 0 ? bias_radians : -bias_radians);
        float snap_point_radians_increase = -snap_point_radians + (current_position >= 0 ? -bias_radians : bias_radians);

        int32_t num_positions = config.max_position - config.min_position + 1;
        bool recently_on_endstop = (last_oob_ms != 0 && (now_ms - last_oob_ms < ENDSTOP_STEP_DEBOUNCE_MS));
        if (config.position_width_radians > 0) {
            // Step-count hysteresis while settling on an endstop prevents min/max display number flicker without trapping torque!
            float min_step_mult = (recently_on_endstop && current_position == config.min_position) ? 1.35f : 1.0f;
            float max_step_mult = (recently_on_endstop && current_position == config.max_position) ? 1.35f : 1.0f;
            while (angle_to_detent_center > snap_point_radians_decrease * max_step_mult
                    && (num_positions <= 0 || current_position > config.min_position)) {
                current_detent_center += config.position_width_radians;
                angle_to_detent_center -= config.position_width_radians;
                current_position--;
                consecutive_detent_steps = (consecutive_detent_steps <= 0) ? (consecutive_detent_steps - 1) : -1;
                snap_point_radians_decrease = snap_point_radians + (current_position <= 0 ? bias_radians : -bias_radians);
                max_step_mult = 1.0f;
            }
            while (angle_to_detent_center < snap_point_radians_increase * min_step_mult
                    && (num_positions <= 0 || current_position < config.max_position)) {
                current_detent_center -= config.position_width_radians;
                angle_to_detent_center += config.position_width_radians;
                current_position++;
                consecutive_detent_steps = (consecutive_detent_steps >= 0) ? (consecutive_detent_steps + 1) : 1;
                snap_point_radians_increase = -snap_point_radians + (current_position >= 0 ? -bias_radians : bias_radians);
                min_step_mult = 1.0f;
            }
        }

        latest_sub_position_unit = -angle_to_detent_center / config.position_width_radians;

        // Widen deadzone slightly if micro-vibration is detected so limit cycles collapse immediately into silence
        float dz_rad = DEAD_ZONE_RAD * (1.0f + 1.5f * vib_level);
        float dz_pct = DEAD_ZONE_DETENT_PERCENT * (1.0f + 1.0f * vib_level);
        float dead_zone_adjustment = CLAMP(
            angle_to_detent_center,
            fmaxf(-config.position_width_radians * dz_pct, -dz_rad),
            fminf(config.position_width_radians * dz_pct, dz_rad));

        // Strictly one-sided instant endstop check (zero exit delay so it never pushes inward past the wall!)
        bool out_of_bounds = !cogging_active && num_positions > 0
            && ((angle_to_detent_center > 0.0f && current_position == config.min_position)
                || (angle_to_detent_center < 0.0f && current_position == config.max_position));

        // While following, a spring around the commanded position replaces the detents; past an end,
        // whichever of it and the endstop pushes harder inward is used
        const float active_width_rad = cogging_active ? COGGING_WIDTH_RAD : config.position_width_radians;
        const float active_position = cogging_active
            ? (2000.0f - (shaft_angle - cogging_origin) / COGGING_WIDTH_RAD)
            : (current_position + latest_sub_position_unit);
        const float follow_error = follow_track.advance(dt, active_position, active_width_rad,
            cogging_active || num_positions > 0,
            cogging_active ? 0 : config.min_position,
            cogging_active ? 4000 : config.max_position);
        const bool following = follow_track.active;

        // Multi-detent travel gate: prevents strong coarse detent self-snaps (< 1.1 detent widths)
        // from falsely triggering flywheel coasting or collapsing detent_scale
        const bool has_detents = config.detent_strength_unit > 0.0f;
        bool travel_unlocked = false;
        if (has_detents) {
            float min_unlock_rad = fmaxf(2.25f * config.position_width_radians, radians(12.0f));
            travel_unlocked = (fabsf(monotonic_travel) >= min_unlock_rad) && (abs(consecutive_detent_steps) >= 2);
        } else {
            travel_unlocked = fabsf(monotonic_travel) >= radians(5.0f);
        }
        const bool moving_downhill_into_detent = (angle_to_detent_center * velocity_lpf) < 0.0f;

        // Virtual flywheel inertia update (supports both smooth flywheel and hybrid MagSpeed ratchet-to-freespin)
        float inertia_torque = 0.0f;
        const float kick_velocity = has_detents
            ? (config.detent_fade_speed_rad_per_sec > 0.0f ? fmaxf(2.5f, config.detent_fade_speed_rad_per_sec * 0.7f) : INERTIA_KICK_DETENT_RAD_PER_SEC)
            : INERTIA_KICK_SMOOTH_RAD_PER_SEC;
        // Only running into an endstop starts the lockout; a knob resting on one, or pressed into it, can be flicked away at once
        if (out_of_bounds && (virtual_velocity != 0.0f
                || (angle_to_detent_center * velocity_lpf > 0.0f && fabsf(velocity_lpf) > ENDSTOP_IMPACT_RAD_PER_SEC))) {
            last_endstop_impact_ms = now_ms;
        }
        const bool oob_lockout_expired = (last_endstop_impact_ms == 0) || (now_ms - last_endstop_impact_ms > ENDSTOP_REARM_LOCKOUT_MILLIS);
        const bool settle_lockout_expired = (last_coast_stop_ms == 0) || (now_ms - last_coast_stop_ms > 100);
        if (config.inertia_unit > 0.0f && oob_lockout_expired && settle_lockout_expired
                && fabsf(velocity_lpf) < fminf(1.5f, kick_velocity * 0.4f)) {
            inertia_rearm_ready = true;
        }

        if (config.inertia_unit <= 0.0f || out_of_bounds) {
            if (out_of_bounds) {
                last_oob_ms = now_ms;
                if (virtual_velocity != 0.0f) {
                    virtual_velocity = 0.0f;
                    inertia_rearm_ready = false;
                    inertia_hand_driven = false;
                    monotonic_travel = 0.0f;
                    consecutive_detent_steps = 0;
                    last_coast_stop_ms = now_ms;
                    grab_detect_start_ms = 0;
                    boost_detect_start_ms = 0;
                }
            }
            if (config.inertia_unit <= 0.0f) {
                virtual_velocity = 0.0f;
                inertia_hand_driven = false;
            }
        } else {
            // If coasting and rotor reverses (caught by a strong coarse detent ridge or hand), kill coasting immediately
            // instead of bouncing off the ridge and relaunching in reverse!
            if (virtual_velocity != 0.0f && !inertia_hand_driven && (velocity_lpf * virtual_velocity < -0.15f)) {
                virtual_velocity = 0.0f;
                inertia_rearm_ready = false;
                monotonic_travel = 0.0f;
                consecutive_detent_steps = 0;
                last_coast_stop_ms = now_ms;
                grab_detect_start_ms = 0;
                boost_detect_start_ms = 0;
            }

            bool hand_started_spin = oob_lockout_expired
                && virtual_velocity == 0.0f
                && inertia_rearm_ready
                && travel_unlocked
                && (!has_detents || !moving_downhill_into_detent)
                && fabsf(velocity_lpf) >= kick_velocity;

            if (hand_started_spin) {
                virtual_velocity = CLAMP(velocity_lpf, -INERTIA_MAX_RAD_PER_SEC, INERTIA_MAX_RAD_PER_SEC);
                inertia_hand_driven = true;
                grab_detect_start_ms = 0;
                boost_detect_start_ms = 0;
            } else if (virtual_velocity != 0.0f) {
                if (inertia_hand_driven) {
                    // The drive is off in this state, so only the hand can raise the speed the flywheel takes on
                    float speed = sgn(virtual_velocity) * velocity_lpf;
                    if (speed > fabsf(virtual_velocity)) {
                        virtual_velocity = CLAMP(velocity_lpf, -INERTIA_MAX_RAD_PER_SEC, INERTIA_MAX_RAD_PER_SEC);
                    } else if (speed < fabsf(virtual_velocity) - fmaxf(0.5f, 0.1f * fabsf(virtual_velocity))) {
                        inertia_hand_driven = false;
                    }
                } else {
                    // Viscous + dry bearing friction decay guarantees finite-time stop without creeping
                    float effective_inertia = CLAMP(config.inertia_unit, 0.05f, 10.0f);
                    float inv_mass = 1.0f / (0.25f + effective_inertia);
                    float visc_decay = 1.1f * inv_mass;
                    float dry_decay = 1.2f * inv_mass;
                    float speed = fabsf(virtual_velocity);
                    speed = speed * fmaxf(0.0f, 1.0f - visc_decay * dt) - dry_decay * dt;
                    if (speed <= INERTIA_STOP_RAD_PER_SEC) {
                        virtual_velocity = 0.0f;
                        inertia_rearm_ready = false;
                        monotonic_travel = 0.0f;
                        consecutive_detent_steps = 0;
                        last_coast_stop_ms = now_ms;
                    } else {
                        virtual_velocity = sgn(virtual_velocity) * speed;
                    }

                    // Detect finger touch/grab or final detent catch stopping the coasting rotor
                    if (virtual_velocity != 0.0f) {
                        float lag = fabsf(virtual_velocity) - sgn(virtual_velocity) * velocity_lpf;

                        // Faster than the flywheel: cut the drive and only follow if it stays faster, i.e. a hand is pushing
                        if (lag < -(1.0f + 0.1f * fabsf(virtual_velocity))) {
                            if (boost_detect_start_ms == 0) {
                                boost_detect_start_ms = now_ms;
                            } else if (now_ms - boost_detect_start_ms >= INERTIA_BOOST_DETECT_MILLIS) {
                                inertia_hand_driven = true;
                                boost_detect_start_ms = 0;
                            }
                        } else {
                            boost_detect_start_ms = 0;
                        }

                        bool stopped_by_hand_or_detent = fabsf(velocity_lpf) < fminf(0.6f, 0.4f * fabsf(virtual_velocity));
                        bool slowed_by_hand_or_detent = (fabsf(velocity_lpf) < fabsf(virtual_velocity) * 0.5f) && (lag > 3.0f);
                        if (stopped_by_hand_or_detent || slowed_by_hand_or_detent) {
                            if (grab_detect_start_ms == 0) {
                                grab_detect_start_ms = now_ms;
                            } else if (now_ms - grab_detect_start_ms >= 20) {
                                virtual_velocity = 0.0f;
                                inertia_rearm_ready = false;
                                monotonic_travel = 0.0f;
                                consecutive_detent_steps = 0;
                                last_coast_stop_ms = now_ms;
                                grab_detect_start_ms = 0;
                            }
                        } else {
                            grab_detect_start_ms = 0;
                        }
                    } else {
                        grab_detect_start_ms = 0;
                        boost_detect_start_ms = 0;
                    }
                }
            }

            if (virtual_velocity != 0.0f) {
                if (!inertia_hand_driven && boost_detect_start_ms == 0) {
                    // Mostly feedforward: the motor settles at voltage / back-EMF within a few ms, so a small correction is enough
                    float spin_dir = sgn(virtual_velocity);
                    float lag = fabsf(virtual_velocity) - spin_dir * velocity_lpf;
                    float drive_mag = INERTIA_BEMF_V_PER_RAD_S * fabsf(virtual_velocity) + INERTIA_COULOMB_VOLTS + INERTIA_FOLLOW_V_PER_RAD_S * lag;
                    inertia_torque = spin_dir * CLAMP<float>(drive_mag, 0.0f, FOC_VOLTAGE_LIMIT);
                }
            }
        }
        if (follow_track.active) {
            // The motor's own motion must not be taken for a flick, now or as following ends
            virtual_velocity = 0.0f;
            inertia_torque = 0.0f;
            inertia_hand_driven = false;
            inertia_rearm_ready = false;
        }

        // Velocity-mapped detent strength curve:
        // Only unlock velocity fade-out once multi-detent travel is confirmed (or flywheel is coasting),
        // and never reduce detent_scale while the detent spring itself is pulling the rotor downhill!
        float target_detent_scale = 1.0f;
        if (!out_of_bounds && has_detents) {
            float fade_speed = config.detent_fade_speed_rad_per_sec;
            if (fade_speed <= 0.0f && config.inertia_unit > 0.0f) {
                fade_speed = DEFAULT_DETENT_FADE_RAD_PER_SEC;
            }
            if (fade_speed > 0.0f && (virtual_velocity != 0.0f || travel_unlocked)) {
                float speed_ref = fmaxf(fabsf(velocity_lpf), fabsf(virtual_velocity));
                float u = CLAMP<float>(speed_ref / fade_speed, 0.0f, 1.0f);
                float curve_exp = (config.detent_speed_curve > 0.0f)
                    ? CLAMP<float>(config.detent_speed_curve, 0.1f, 10.0f)
                    : ((config.inertia_unit > 0.0f) ? DEFAULT_DETENT_SPEED_CURVE : 1.0f);
                target_detent_scale = (u >= 1.0f) ? 0.0f : powf(1.0f - u, curve_exp);
            }
            if (virtual_velocity == 0.0f && moving_downhill_into_detent && target_detent_scale < detent_scale_lpf) {
                target_detent_scale = detent_scale_lpf;
            }
        }
        detent_scale_lpf += DETENT_SCALE_SLEW_ALPHA * (target_detent_scale - detent_scale_lpf);
        float detent_scale = out_of_bounds ? 1.0f : detent_scale_lpf;

        // Passive vibration suppression: reduce spring/derivative gain without injecting phase-lagged velocity torque.
        // It hears the motor's cogging as buzz at 1 rad/s, and following cannot spare the spring, so it stays out of that
        const float vib_applied = following ? 0.0f : vib_level;
        float vib_gain_scale = 1.0f - VIB_MAX_GAIN_REDUCTION * vib_applied;
        float vib_d_scale = 1.0f - 0.95f * vib_applied;
        float raw_p = out_of_bounds
            ? fminf(MAX_STABLE_SPRING_P, config.endstop_strength_unit * 4.0f)
            : fminf(MAX_STABLE_SPRING_P, config.detent_strength_unit * FOC_PID_P * detent_scale);
        motor.PID_velocity.limit = FOC_VOLTAGE_LIMIT;
        motor.PID_velocity.P = raw_p * vib_gain_scale;
        // Scale derivative by 0.2x for 5 kHz vs original 1 kHz Ts, plus speed curve & vibration suppression
        motor.PID_velocity.D = out_of_bounds ? 0.0f : (configured_pid_d * 0.2f * detent_scale * vib_d_scale);

        float applied_torque = 0.0f;
        float detent_torque = 0.0f;
        if (fabsf(windowed_velocity) > RUNAWAY_RAD_PER_SEC) {
            // Don't apply torque if velocity is too high (helps avoid positive feedback loop/runaway)
            virtual_velocity = 0.0f;
            motor.move(0);
        } else {
            float input = -angle_to_detent_center + dead_zone_adjustment;
            bool in_active_detent = has_detents;
            if (!following && !out_of_bounds && config.detent_positions_count > 0) {
                in_active_detent = false;
                for (uint8_t i = 0; i < config.detent_positions_count; i++) {
                    if (config.detent_positions[i] == current_position) {
                        in_active_detent = true;
                        break;
                    }
                }
                if (!in_active_detent) {
                    input = 0;
                }
            }
            float settle_damping = 0.0f;
            if (following) {
                const float follow_p = fminf(MAX_STABLE_SPRING_P, follow_tuning.strength * FOC_PID_P);
                const float follow_damping = follow_tuning.derivative * (follow_error - follow_last_error) / dt;
                const float commanded_velocity = follow_track.commanded_per_second * active_width_rad;
                if (follow_track.hand_nonce != follow_integral_nonce) {
                    // It was pushing the way the motor was going; the hand has not asked for that
                    follow_integral_nonce = follow_track.hand_nonce;
                    follow_integral = 0;
                    follow_cogging_scale = 0;
                } else if (fabsf(commanded_velocity) < FOLLOW_MOVING_RAD_PER_SEC) {
                    // Left on, it would wind up against a held knob and hunt around a resting one
                    follow_integral -= follow_integral * fminf(1.0f, dt / FOLLOW_INTEGRAL_FADE_SECONDS);
                    follow_cogging_scale -= follow_cogging_scale * fminf(1.0f, dt / FOLLOW_INTEGRAL_FADE_SECONDS);
                } else {
                    // Counting only a little of a large error keeps it from winding up while the shaft sticks; what
                    // it has built would then throw the shaft past the command, so there it lets go fast
                    const float counted = follow_integral * follow_error < 0
                        ? follow_tuning.integral_release * follow_error
                        : CLAMP<float>(follow_error, -follow_tuning.integral_reach, follow_tuning.integral_reach);
                    follow_integral = CLAMP<float>(follow_integral + follow_tuning.integral * counted * dt,
                        -follow_tuning.integral_max, follow_tuning.integral_max);
                    follow_cogging_scale += (1.0f - follow_cogging_scale) * fminf(1.0f, dt / FOLLOW_COGGING_RAMP_SECONDS);
                }
                if (out_of_bounds && (angle_to_detent_center < 0.0f ? follow_integral < 0.0f : follow_integral > 0.0f)) {
                    follow_integral = 0;
                }
                const float cogging_feed = (!cogging_active && follow_tuning.cogging != 0.0f)
                    ? follow_tuning.cogging * follow_cogging_scale * coggingVolts(shaft_angle)
                    : 0.0f;
                float push = follow_p * follow_error + follow_integral + cogging_feed;
                if (out_of_bounds) {
                    const float endstop_torque = motor.PID_velocity(input);
                    if ((angle_to_detent_center < 0.0f ? endstop_torque - push : push - endstop_torque) > 0.0f) {
                        push = endstop_torque;
                    }
                }
                detent_torque = push + follow_damping;
            } else {
                detent_torque = motor.PID_velocity(input);
                if (!out_of_bounds && virtual_velocity == 0.0f && in_active_detent && config.position_width_radians >= radians(3.0f)) {
                    // Critically damp steep coarse detent snaps when not coasting so they settle dead-on center without overshooting
                    settle_damping = -0.08f * detent_scale * velocity_lpf;
                }
            }
            follow_last_error = follow_error;
            float torque = detent_torque + inertia_torque + settle_damping;
            torque = CLAMP<float>(torque, -FOC_VOLTAGE_LIMIT, FOC_VOLTAGE_LIMIT);
            applied_torque = torque;
            torque *= rotation_sign;
            motor.move(torque);
            if (following) {
                // The library would apply this only after the next sensor read; following cannot be damped through that delay
                motor.setPhaseVoltage(motor.voltage.q, motor.voltage.d, motor.electrical_angle);
            }
        }

        if (telemetry_enabled && now_ms - last_telemetry_ms >= 25) {
            snprintf(
                telemetry_buf_,
                sizeof(telemetry_buf_),
                "TELEM t=%lu pos=%d sub=%.2f ang=%.2f vel=%.2f v_lpf=%.2f v_virt=%.2f t_det=%.2f t_iner=%.2f t_tot=%.2f d_scl=%.2f oob=%d vib=%.2f",
                (unsigned long)now_ms,
                current_position,
                latest_sub_position_unit,
                shaft_angle,
                shaft_velocity,
                velocity_lpf,
                virtual_velocity,
                detent_torque,
                inertia_torque,
                applied_torque,
                detent_scale,
                out_of_bounds ? 1 : 0,
                vib_level);
            log(telemetry_buf_);
            last_telemetry_ms = now_ms;
        }

        // The knob cannot be watched from outside its case, so it says once a second how following is going
        const float follow_position = active_position;
        if (!follow_track.active) {
            follow_integral = 0;
            follow_cogging_scale = 0;
            follow_loops = 0;
            follow_report_ms = now_ms;
            follow_reported_nonce = follow_track.hand_nonce;
            follow_reported_position = follow_position;
            follow_run_seconds = 0;
            follow_run_hands = 0;
            follow_run_vib_sum = 0;
        } else {
            if (follow_loops == 0) {
                follow_held_loops = 0;
                follow_error_sum = follow_error_max = follow_torque_sum = follow_vib_max = 0;
                follow_speed_min = 1e9f;
                follow_speed_max = -1e9f;
                follow_window_ms = now_ms;
                follow_window_position = follow_position;
            }
            follow_loops++;
            follow_held_loops += follow_track.held_back ? 1 : 0;
            follow_error_sum += fabsf(follow_error);
            follow_error_max = fmaxf(follow_error_max, fabsf(follow_error));
            follow_torque_sum += fabsf(applied_torque);
            follow_vib_max = fmaxf(follow_vib_max, vib_level);
            if (now_ms - follow_window_ms >= 20) {
                const float speed = -(follow_position - follow_window_position) * active_width_rad * 1000.0f / (now_ms - follow_window_ms);
                follow_speed_min = fminf(follow_speed_min, speed);
                follow_speed_max = fmaxf(follow_speed_max, speed);
                follow_window_ms = now_ms;
                follow_window_position = follow_position;
            }
            if (now_ms - follow_report_ms >= FOLLOW_REPORT_MILLIS) {
                const uint8_t hands = follow_track.hand_nonce - follow_reported_nonce;
                follow_run_seconds++;
                follow_run_hands += hands;
                follow_run_vib_sum += follow_vib_max;
                snprintf(
                    report_buf_,
                    sizeof(report_buf_),
                    "follow t=%us off=%.0f/%.0fmrad v=%.2f vib=%.2f/%.2f held=%d%% hands=%u/%u spd=%.2f/%.2f rip=%.2f..%.2f pos=%.1f",
                    (unsigned)follow_run_seconds,
                    1000.0f * follow_error_sum / follow_loops,
                    1000.0f * follow_error_max,
                    follow_torque_sum / follow_loops,
                    follow_vib_max,
                    follow_run_vib_sum / follow_run_seconds,
                    (int)(100 * follow_held_loops / follow_loops),
                    (unsigned)hands,
                    (unsigned)follow_run_hands,
                    -(follow_position - follow_reported_position) * active_width_rad * 1000.0f / (now_ms - follow_report_ms),
                    -follow_track.target_per_second * active_width_rad,
                    follow_speed_min,
                    follow_speed_max,
                    follow_position);
                log(report_buf_);
                follow_loops = 0;
                follow_report_ms = now_ms;
                follow_reported_nonce = follow_track.hand_nonce;
                follow_reported_position = follow_position;
            }
        }

        if (cogging_active) {
            float wrapped = fmodf(shaft_angle, _2PI);
            if (wrapped < 0.0f) wrapped += _2PI;
            const size_t bin = (size_t)(wrapped * (COGGING_BINS / _2PI)) & (COGGING_BINS - 1);
            const uint32_t max_phase_ms = (uint32_t)((_2PI / cogging_speed) * 2500.0f) + 5000;
            if (now_ms - cogging_phase_ms > max_phase_ms) {
                follow_track.cancel();
                follow_track.hand_rad = follow_tuning.hand;
                follow_integral = 0;
                cogging_state = CoggingState::IDLE;
                log("bench done cogging timeout");
            } else if (cogging_state == CoggingState::WARMUP_FWD) {
                if (shaft_angle - cogging_phase_start >= COGGING_WARMUP_RAD) {
                    cogging_phase_start = shaft_angle;
                    cogging_phase_ms = now_ms;
                    cogging_state = CoggingState::RECORD_FWD;
                }
            } else if (cogging_state == CoggingState::RECORD_FWD) {
                cogging_sum[0][bin] += applied_torque;
                if (cogging_count[0][bin] < 65535) cogging_count[0][bin]++;
                if (shaft_angle - cogging_phase_start >= _2PI) {
                    follow_integral = 0;
                    follow_last_error = 0;
                    follow_track.cancel();
                    follow_track.set(active_position, cogging_speed / COGGING_WIDTH_RAD, active_position);
                    cogging_phase_start = shaft_angle;
                    cogging_phase_ms = now_ms;
                    cogging_state = CoggingState::WARMUP_REV;
                }
            } else if (cogging_state == CoggingState::WARMUP_REV) {
                if (cogging_phase_start - shaft_angle >= COGGING_WARMUP_RAD) {
                    cogging_phase_start = shaft_angle;
                    cogging_phase_ms = now_ms;
                    cogging_state = CoggingState::RECORD_REV;
                }
            } else if (cogging_state == CoggingState::RECORD_REV) {
                cogging_sum[1][bin] += applied_torque;
                if (cogging_count[1][bin] < 65535) cogging_count[1][bin]++;
                if (cogging_phase_start - shaft_angle >= _2PI) {
                    follow_track.cancel();
                    follow_track.hand_rad = follow_tuning.hand;
                    follow_integral = 0;
                    cogging_min_samples = 65535;
                    cogging_empty_bins = 0;
                    for (size_t d = 0; d < 2; d++) {
                        for (size_t b = 0; b < COGGING_BINS; b++) {
                            if (cogging_count[d][b] == 0) cogging_empty_bins++;
                            if (cogging_count[d][b] < cogging_min_samples) cogging_min_samples = cogging_count[d][b];
                        }
                        finalizeCoggingSweep(cogging_sum[d], cogging_count[d]);
                    }
                    float mean = 0.0f;
                    for (size_t b = 0; b < COGGING_BINS; b++) {
                        mean += 0.5f * (cogging_sum[0][b] + cogging_sum[1][b]);
                    }
                    mean /= COGGING_BINS;
                    for (size_t b = 0; b < COGGING_BINS; b++) {
                        const float volts = 0.5f * (cogging_sum[0][b] + cogging_sum[1][b]) - mean;
                        const int quantized = (int)roundf(volts / COGGING_UNIT_VOLTS);
                        cogging_table[b] = (int8_t)CLAMP<int>(quantized, -128, 127);
                    }
                    cogging_table_valid = true;
                    motor.move(0);
                    motor.loopFOC();
                    cogging_saved = configuration_.setCoggingAndSave(cogging_table, COGGING_BINS);
                    last_loop_us = micros();
                    last_vel_sample_us = last_loop_us;
                    prev_vel_angle = rotation_sign * motor.shaftAngle();
                    prev_travel_angle = prev_vel_angle;
                    now_ms = millis();
                    cogging_sent = 0;
                    cogging_sent_ms = now_ms;
                    cogging_state = CoggingState::DUMP;
                }
            }
        } else if (cogging_state == CoggingState::DUMP && now_ms - cogging_sent_ms >= 40) {
            if (cogging_sent < COGGING_BINS) {
                int length = snprintf(report_buf_, sizeof(report_buf_), "bench cog %03u ", (unsigned)cogging_sent);
                for (size_t i = 0; i < COGGING_PER_LINE; i++) {
                    const size_t b = cogging_sent + i;
                    const int16_t fwd = (int16_t)CLAMP<float>(roundf(cogging_sum[0][b] * 10000.0f), -32000.0f, 32000.0f);
                    const int16_t rev = (int16_t)CLAMP<float>(roundf(cogging_sum[1][b] * 10000.0f), -32000.0f, 32000.0f);
                    length += snprintf(report_buf_ + length, sizeof(report_buf_) - length, "%04x%04x",
                        (uint16_t)fwd, (uint16_t)rev);
                }
                log(report_buf_);
                cogging_sent += COGGING_PER_LINE;
            } else {
                snprintf(report_buf_, sizeof(report_buf_), "bench done cogging min=%u empty=%u saved=%d",
                    (unsigned)cogging_min_samples, (unsigned)cogging_empty_bins, cogging_saved ? 1 : 0);
                log(report_buf_);
                cogging_state = CoggingState::IDLE;
            }
            cogging_sent_ms = now_ms;
        }

        if (trace_armed) {
            if (follow_track.active && trace_count < FOLLOW_TRACE_SAMPLES) {
                if (trace_wait_seconds > 0) {
                    trace_wait_seconds -= dt;
                } else {
                    trace_seconds += dt;
                    if (++trace_skipped >= trace_every) {
                        trace_skipped = 0;
                        // Timed from the first sample to the last
                        if (trace_count == 0) {
                            trace_seconds = 0;
                        }
                        follow_trace[trace_count][0] = (int16_t)CLAMP<float>(follow_error * 10000.0f, -32000.0f, 32000.0f);
                        follow_trace[trace_count][1] = (int16_t)CLAMP<float>(applied_torque * 1000.0f, -32000.0f, 32000.0f);
                        follow_trace[trace_count][2] = (int16_t)CLAMP<float>(windowed_velocity * 100.0f, -32000.0f, 32000.0f);
                        trace_count++;
                    }
                }
            } else if (trace_count > 0 && now_ms - trace_sent_ms >= 40) {
                // Full, or following ended early: what there is goes out slowly enough for the log queue
                const size_t whole = trace_count - trace_count % FOLLOW_TRACE_PER_LINE;
                if (trace_sent < whole) {
                    int length = snprintf(report_buf_, sizeof(report_buf_), "bench trc %03u ", (unsigned)trace_sent);
                    for (size_t i = 0; i < FOLLOW_TRACE_PER_LINE; i++) {
                        const int16_t* sample = follow_trace[trace_sent + i];
                        length += snprintf(report_buf_ + length, sizeof(report_buf_) - length, "%04x%04x%04x",
                            (uint16_t)sample[0], (uint16_t)sample[1], (uint16_t)sample[2]);
                    }
                    log(report_buf_);
                    trace_sent += FOLLOW_TRACE_PER_LINE;
                } else {
                    snprintf(report_buf_, sizeof(report_buf_), "bench done trace every=%u us=%u", (unsigned)trace_every, (unsigned)(trace_seconds * 1e6f));
                    log(report_buf_);
                    trace_armed = false;
                }
                trace_sent_ms = now_ms;
            }
        }

        // Publish current status to other registered tasks periodically
        if (now_ms - last_publish > 5) {
            publish({
                .current_position = current_position,
                .sub_position_unit = latest_sub_position_unit,
                .has_config = true,
                .config = config,
                .press_nonce = 0,
                .follow_hand_nonce = follow_track.hand_nonce,
                .following = follow_track.active && !cogging_active,
            });
            last_publish = now_ms;
        }

        uint32_t elapsed_us = micros() - loop_start_us;
        if (elapsed_us < FOC_LOOP_PERIOD_US) {
            delayMicroseconds(FOC_LOOP_PERIOD_US - elapsed_us);
        }
    }
}

void MotorTask::setConfig(const PB_SmartKnobConfig& config) {
    Command command = {
        .command_type = CommandType::CONFIG,
        .data = {
            .config = config,
        }
    };
    xQueueSend(queue_, &command, portMAX_DELAY);
}


void MotorTask::suspend() {
    Command command = {
        .command_type = CommandType::SUSPEND,
        .data = {
            .unused = 0,
        }
    };
    xQueueSend(queue_, &command, portMAX_DELAY);
}

void MotorTask::toggleTelemetry() {
    Command command = {
        .command_type = CommandType::TOGGLE_TELEMETRY,
        .data = {
            .unused = 0,
        }
    };
    xQueueSend(queue_, &command, portMAX_DELAY);
}

void MotorTask::playHaptic(bool press) {
    Command command = {
        .command_type = CommandType::HAPTIC,
        .data = {
            .haptic = {
                .press = press,
            },
        }
    };
    xQueueSend(queue_, &command, portMAX_DELAY);
}

void MotorTask::follow(const PB_Follow& follow) {
    Command command = {
        .command_type = CommandType::FOLLOW,
        .data = {
            .follow = follow,
        }
    };
    // A full queue costs this one update instead of stalling the serial task
    xQueueSend(queue_, &command, 0);
}

void MotorTask::bench(const PB_Bench& bench) {
    Command command = {
        .command_type = CommandType::BENCH,
        .data = {
            .bench = bench,
        }
    };
    xQueueSend(queue_, &command, portMAX_DELAY);
}

static void benchDrive(BLDCMotor& motor, float volts, uint32_t duration_ms) {
    motor.move(volts);
    const uint32_t start_ms = millis();
    while (millis() - start_ms < duration_ms) {
        motor.loopFOC();
        delayMicroseconds(FOC_LOOP_PERIOD_US);
    }
}

// Drives the motor open loop to find the voltage that starts it from rest at several places, and
// the speed it settles at for a range of voltages, each way round
void MotorTask::benchFriction(float max_volts) {
    max_volts = CLAMP<float>(max_volts, 0.2f, FOC_VOLTAGE_LIMIT * 0.5f);
    for (int place = 0; place < 6; place++) {
        for (int direction = 1; direction >= -1; direction -= 2) {
            benchDrive(motor, 0, 250);
            const float start_angle = motor.shaftAngle();
            const uint32_t start_us = micros();
            float volts = 0;
            bool moved = false;
            while (!moved && volts < max_volts) {
                volts = 0.4f * (micros() - start_us) * 1e-6f;
                motor.move(direction * volts);
                motor.loopFOC();
                delayMicroseconds(FOC_LOOP_PERIOD_US);
                moved = fabsf(motor.shaftAngle() - start_angle) > 0.01f;
            }
            snprintf(report_buf_, sizeof(report_buf_), "bench start dir=%+d at=%.2f v=%.2f%s",
                direction, fmodf(start_angle, _2PI), volts, moved ? "" : " stuck");
            log(report_buf_);
            // On a little, so the next start is from another place on the motor
            benchDrive(motor, direction * fminf(max_volts, volts + 0.15f), 80);
        }
    }
    static const float levels[] = {0.15f, 0.2f, 0.3f, 0.4f, 0.5f, 0.7f, 1.0f};
    for (float level : levels) {
        if (level > max_volts) {
            break;
        }
        for (int direction = 1; direction >= -1; direction -= 2) {
            benchDrive(motor, direction * level, 200);
            const float from_angle = motor.shaftAngle();
            float window_angle = from_angle;
            float slowest = 1e9f;
            float fastest = -1e9f;
            for (int window = 0; window < 16; window++) {
                benchDrive(motor, direction * level, 25);
                const float angle = motor.shaftAngle();
                const float speed = direction * (angle - window_angle) / 0.025f;
                window_angle = angle;
                slowest = fminf(slowest, speed);
                fastest = fmaxf(fastest, speed);
            }
            snprintf(report_buf_, sizeof(report_buf_), "bench run v=%+.2f spd=%.2f min=%.2f max=%.2f",
                direction * level, direction * (window_angle - from_angle) / 0.4f, slowest, fastest);
            log(report_buf_);
            benchDrive(motor, 0, 150);
        }
    }
    motor.move(0);
    motor.loopFOC();
    log("bench done friction");
}

void MotorTask::runCalibration() {
    Command command = {
        .command_type = CommandType::CALIBRATE,
        .data = {
            .unused = 0,
        }
    };
    xQueueSend(queue_, &command, portMAX_DELAY);
}

void MotorTask::toggleInvertRotation() {
    Command command = {
        .command_type = CommandType::TOGGLE_INVERT,
        .data = {
            .unused = 0,
        }
    };
    xQueueSend(queue_, &command, portMAX_DELAY);
}


void MotorTask::addListener(QueueHandle_t queue) {
    listeners_.push_back(queue);
}

void MotorTask::publish(const PB_SmartKnobState& state) {
    for (auto listener : listeners_) {
        xQueueOverwrite(listener, &state);
    }
}

void MotorTask::calibrate() {
    // SimpleFOC is supposed to be able to determine this automatically (if you omit params to initFOC), but
    // it seems to have a bug (or I've misconfigured it) that gets both the offset and direction very wrong!
    // So this value is based on experimentation.
    // TODO: dig into SimpleFOC calibration and find/fix the issue

    log("\n\n\nStarting calibration, please DO NOT TOUCH MOTOR until complete!");
    delay(1000);

    motor.controller = MotionControlType::angle_openloop;
    motor.pole_pairs = 1;
    motor.initFOC(0, Direction::CW);

    float a = 0;

    motor.voltage_limit = FOC_VOLTAGE_LIMIT;
    motor.move(a);

    // #### Determine direction motor rotates relative to angle sensor
    for (uint8_t i = 0; i < 200; i++) {
        encoder.update();
        motor.move(a);
        delay(1);
    }
    float start_sensor = encoder.getAngle();

    for (; a < 3 * _2PI; a += 0.01) {
        encoder.update();
        motor.move(a);
        delay(1);
    }

    for (uint8_t i = 0; i < 200; i++) {
        encoder.update();
        delay(1);
    }
    float end_sensor = encoder.getAngle();


    motor.voltage_limit = 0;
    motor.move(a);

    log("");

    float movement_angle = fabsf(end_sensor - start_sensor);
    if (movement_angle < radians(30) || movement_angle > radians(180)) {
        snprintf(buf_, sizeof(buf_), "ERROR! Unexpected sensor change: start=%.2f end=%.2f", start_sensor, end_sensor);
        log(buf_);
        return;
    }

    log("Sensor measures positive for positive motor rotation:");
    if (end_sensor > start_sensor) {
        log("YES, Direction=CW");
        motor.initFOC(0, Direction::CW);
    } else {
        log("NO, Direction=CCW");
        motor.initFOC(0, Direction::CCW);
    }
    snprintf(buf_, sizeof(buf_), "  (start was %.1f, end was %.1f)", start_sensor, end_sensor);
    log(buf_);


    // #### Determine pole-pairs
    // Rotate 20 electrical revolutions and measure mechanical angle traveled, to calculate pole-pairs
    uint8_t electrical_revolutions = 20;
    snprintf(buf_, sizeof(buf_), "Going to measure %d electrical revolutions...", electrical_revolutions);
    log(buf_);
    motor.voltage_limit = FOC_VOLTAGE_LIMIT;
    motor.move(a);
    log("Going to electrical zero...");
    float destination = a + _2PI;
    for (; a < destination; a += 0.03) {
        encoder.update();
        motor.move(a);
        delay(1);
    }
    log("pause..."); // Let momentum settle...
    for (uint16_t i = 0; i < 1000; i++) {
        encoder.update();
        delay(1);
    }
    log("Measuring...");

    start_sensor = motor.sensor_direction * encoder.getAngle();
    destination = a + electrical_revolutions * _2PI;
    for (; a < destination; a += 0.03) {
        encoder.update();
        motor.move(a);
        delay(1);
    }
    for (uint16_t i = 0; i < 1000; i++) {
        encoder.update();
        motor.move(a);
        delay(1);
    }
    end_sensor = motor.sensor_direction * encoder.getAngle();
    motor.voltage_limit = 0;
    motor.move(a);

    if (fabsf(motor.shaft_angle - motor.target) > 1 * PI / 180) {
        log("ERROR: motor did not reach target!");
        while(1) {}
    }

    float electrical_per_mechanical = electrical_revolutions * _2PI / (end_sensor - start_sensor);
    snprintf(buf_, sizeof(buf_), "Electrical angle / mechanical angle (i.e. pole pairs) = %.2f", electrical_per_mechanical);
    log(buf_);

    if (electrical_per_mechanical < 3 || electrical_per_mechanical > 12) {
        snprintf(buf_, sizeof(buf_), "ERROR! Unexpected calculated pole pairs: %.2f", electrical_per_mechanical);
        log(buf_);
        return;
    }

    int measured_pole_pairs = (int)round(electrical_per_mechanical);
    snprintf(buf_, sizeof(buf_), "Pole pairs set to %d", measured_pole_pairs);
    log(buf_);

    delay(1000);


    // #### Determine mechanical offset to electrical zero
    // Measure mechanical angle at every electrical zero for several revolutions
    motor.voltage_limit = FOC_VOLTAGE_LIMIT;
    motor.move(a);
    float offset_x = 0;
    float offset_y = 0;
    float destination1 = (floor(a / _2PI) + measured_pole_pairs / 2.) * _2PI;
    float destination2 = (floor(a / _2PI)) * _2PI;
    for (; a < destination1; a += 0.4) {
        motor.move(a);
        delay(100);
        for (uint8_t i = 0; i < 100; i++) {
            encoder.update();
            delay(1);
        }
        float real_electrical_angle = _normalizeAngle(a);
        float measured_electrical_angle = _normalizeAngle( (float)(motor.sensor_direction * measured_pole_pairs) * encoder.getMechanicalAngle()  - 0);

        float offset_angle = measured_electrical_angle - real_electrical_angle;
        offset_x += cosf(offset_angle);
        offset_y += sinf(offset_angle);

        snprintf(buf_, sizeof(buf_), "%.2f, %.2f, %.2f", degrees(real_electrical_angle), degrees(measured_electrical_angle), degrees(_normalizeAngle(offset_angle)));
        log(buf_);
    }
    for (; a > destination2; a -= 0.4) {
        motor.move(a);
        delay(100);
        for (uint8_t i = 0; i < 100; i++) {
            encoder.update();
            delay(1);
        }
        float real_electrical_angle = _normalizeAngle(a);
        float measured_electrical_angle = _normalizeAngle( (float)(motor.sensor_direction * measured_pole_pairs) * encoder.getMechanicalAngle()  - 0);

        float offset_angle = measured_electrical_angle - real_electrical_angle;
        offset_x += cosf(offset_angle);
        offset_y += sinf(offset_angle);

        snprintf(buf_, sizeof(buf_), "%.2f, %.2f, %.2f", degrees(real_electrical_angle), degrees(measured_electrical_angle), degrees(_normalizeAngle(offset_angle)));
        log(buf_);
    }
    motor.voltage_limit = 0;
    motor.move(a);

    float avg_offset_angle = atan2f(offset_y, offset_x);


    // #### Apply settings
    motor.pole_pairs = measured_pole_pairs;
    motor.zero_electric_angle = avg_offset_angle + _3PI_2;
    motor.voltage_limit = FOC_VOLTAGE_LIMIT;
    motor.controller = MotionControlType::torque;

    log("");
    log("RESULTS:");
    snprintf(buf_, sizeof(buf_), "  ZERO_ELECTRICAL_OFFSET: %.2f", motor.zero_electric_angle);
    log(buf_);
    if (motor.sensor_direction == Direction::CW) {
        log("  FOC_DIRECTION: Direction::CW");
    } else {
        log("  FOC_DIRECTION: Direction::CCW");
    }
    snprintf(buf_, sizeof(buf_), "  MOTOR_POLE_PAIRS: %d", motor.pole_pairs);
    log(buf_);

    log("");
    log("Saving to persistent configuration...");
    PB_MotorCalibration calibration = {
        .calibrated = true,
        .zero_electrical_offset = motor.zero_electric_angle,
        .direction_cw = motor.sensor_direction == Direction::CW,
        .pole_pairs = motor.pole_pairs,
    };
    if (configuration_.setMotorCalibrationAndSave(calibration)) {
        log("Success!");
    }
}

void MotorTask::checkSensorError() {
#if SENSOR_TLV
    if (encoder.getAndClearError()) {
        log("LOCKED!");
    }
#elif SENSOR_MT6701
    MT6701Error error = encoder.getAndClearError();
    if (error.error) {
        snprintf(buf_, sizeof(buf_), "CRC error. Received %d; calculated %d", error.received_crc, error.calculated_crc);
        log(buf_);
    }
#endif
}

void MotorTask::setLogger(Logger* logger) {
    logger_ = logger;
}

void MotorTask::log(const char* msg) {
    if (logger_ != nullptr) {
        logger_->log(msg);
    }
}
