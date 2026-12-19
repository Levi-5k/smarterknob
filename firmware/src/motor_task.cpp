#include <SimpleFOC.h>

#include "motor_task.h"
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

// Passive micro-vibration detection (reduces spring gain + widens deadzone when buzzing; never injects delayed velocity)
static const float VIB_BARELY_MOVING_RAD_PER_SEC = 1.2f;
static const float VIB_ANG_FAST_ALPHA = 0.30f;
static const float VIB_ANG_SLOW_ALPHA = 0.008f;
static const float VIB_VEL_NET_ALPHA = 0.04f;
static const float VIB_MIN_ANG_OSC_RAD = 0.0014f;
static const float VIB_MIN_VEL_OSC_RAD_PER_SEC = 0.65f;
static const float VIB_MAX_GAIN_REDUCTION = 0.75f;


MotorTask::MotorTask(const uint8_t task_core, Configuration& configuration) : Task("Motor", 4000, 1, task_core), configuration_(configuration) {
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
                case CommandType::TOGGLE_INVERT: {
                    invert_rotation = !invert_rotation;
                    rotation_sign = invert_rotation ? -1.0f : 1.0f;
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
        if (fabsf(idle_check_velocity_ewma) > IDLE_VELOCITY_RAD_PER_SEC || virtual_velocity != 0.0f) {
            last_idle_start = 0;
        } else {
            if (last_idle_start == 0) {
                last_idle_start = now_ms;
            }
        }
        if (last_idle_start > 0 && now_ms - last_idle_start > IDLE_CORRECTION_DELAY_MILLIS && fabsf(shaft_angle - current_detent_center) < IDLE_CORRECTION_MAX_ANGLE_RAD) {
            current_detent_center = shaft_angle * IDLE_CORRECTION_RATE_ALPHA + current_detent_center * (1 - IDLE_CORRECTION_RATE_ALPHA);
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
        bool out_of_bounds = num_positions > 0
            && ((angle_to_detent_center > 0.0f && current_position == config.min_position)
                || (angle_to_detent_center < 0.0f && current_position == config.max_position));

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

        // Passive vibration suppression: reduce spring/derivative gain without injecting phase-lagged velocity torque
        float vib_gain_scale = 1.0f - VIB_MAX_GAIN_REDUCTION * vib_level;
        float vib_d_scale = 1.0f - 0.95f * vib_level;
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
            if (!out_of_bounds && config.detent_positions_count > 0) {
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
            detent_torque = motor.PID_velocity(input);
            float settle_damping = 0.0f;
            if (!out_of_bounds && virtual_velocity == 0.0f && in_active_detent && config.position_width_radians >= radians(3.0f)) {
                // Critically damp steep coarse detent snaps when not coasting so they settle dead-on center without overshooting
                settle_damping = -0.08f * detent_scale * velocity_lpf;
            }
            float torque = detent_torque + inertia_torque + settle_damping;
            torque = CLAMP<float>(torque, -FOC_VOLTAGE_LIMIT, FOC_VOLTAGE_LIMIT);
            applied_torque = torque;
            torque *= rotation_sign;
            motor.move(torque);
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

        // Publish current status to other registered tasks periodically
        if (now_ms - last_publish > 5) {
            publish({
                .current_position = current_position,
                .sub_position_unit = latest_sub_position_unit,
                .has_config = true,
                .config = config,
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
