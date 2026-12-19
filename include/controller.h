#ifndef CONTROLLER_H
#define CONTROLLER_H


#include "motor.h"
#include "pulse_counter.h"
#include "BajaCan.h"
#include <string>
#include "filter.h"
#include "config.h"


/**
 * @brief Minimal PID helper used for local control experiments.
 */
class PID {
    public:
        /**
         * @brief Construct a PID with configured gains.
         * @param kp Proportional gain.
         * @param ki Integral gain.
         * @param kd Derivative gain.
         */
        PID(float kp, float ki, float kd) : kp(kp), ki(ki), kd(kd), prevError(0), integral(0) {}

        /**
         * @brief Compute PID output using the current error and timestep.
         * @param setpoint Target value.
         * @param measured Current value.
         * @param dt Step time in seconds.
         * @return PID output.
         */
        float calculate(float setpoint, float measured, float dt) {
            float error = setpoint - measured;
            integral += error * dt;
            float derivative = (error - prevError) / dt;
            prevError = error;
            return kp * error + ki * integral + kd * derivative;
        }

    private:
        float kp;
        float ki;
        float kd;
        float prevError;
        float integral;
};


/**
 * @brief High-level control modes for the CVT controller.
 */
enum ControlMode {
    TORQUE,
    POWER,
    MANUAL,
    DEBUG,
    HOMING,
    BRAKE_CHECK,
    ACCELERATION
};

/**
 * @brief Convert a control mode enum to a log-friendly string.
 * @param mode Mode to convert.
 * @return String representation of the mode.
 */
inline std::string controlModeToString(ControlMode mode) {
    switch (mode) {
        case TORQUE: return "TORQUE";
        case POWER: return "POWER";
        case MANUAL: return "MANUAL";
        case DEBUG: return "DEBUG";
        case HOMING: return "HOMING";
        case BRAKE_CHECK: return "BRAKE_CHECK";
        case ACCELERATION: return "ACCELERATION";
        default: return "UNKNOWN";
    }
}


/**
 * @brief Coordinates CVT control, motor motion, and telemetry.
 */
class Controller {
    public:
        /**
         * @brief Construct the controller and its subsystems.
         */
        Controller();

        /**
         * @brief Initialize timers, I/O, motor driver, and CAN.
         */
        void init();

        /**
         * @brief FreeRTOS timer handle used by main health checks.
         */
        TimerHandle_t controller_timer;

        /**
         * @brief Build a human-readable telemetry snapshot.
         * @return Multi-line log string.
         */
        std::string log() {
            return motor.log() +
                   "\n>Engine_RPM:" + std::to_string(enginePulseCounter.getFilteredRPM()) +
                   "\n>control_mode:" + controlModeToString(this->controlMode) + "|t";
        }

        struct Telemetry {
            float engineRPM;
            int motorSetpoint;
            int motorPosition;
        };

        Telemetry telemetrySnapshot();

        /** @brief Format engine RPM and motor setpoint for Teleplot. */
        std::string rpmSetpointLog() {
            const Telemetry sample = telemetrySnapshot();
            return ">Engine_RPM:" + std::to_string(sample.engineRPM) +
                   "\n>setpoint:" + std::to_string(sample.motorSetpoint);
        }

    private:
        /**
         * @brief Periodic control tick executed by the controller timer.
         */
        void timerCallback();

        /**
         * @brief Translate engine RPM into a sheave position setpoint.
         * @param engineRPM Current engine speed.
         * @return Motor setpoint in steps.
         */
        int rpmToSetpoint(float engineRPM);

        /**
         * @brief Perform the limit-switch homing sequence.
         * @return Motor setpoint for the current homing step.
         */
        int homingRoutine();

        /**
         * @brief Reset homing state to begin a new sequence.
         */
        void resetHomingRoutine();

        /**
         * @brief Publish telemetry over CAN.
         */
        void sendCan();

        /**
         * @brief Update control mode based on manual mode input.
         */
        void setMode();

#if FAKE_RPM_WAVE
        /**
         * @brief If the post-homing fake RPM wave is active, write the override RPM.
         * @param outRPM Overridden RPM when returning true.
         * @return true when fake RPM should replace the sensor reading.
         */
        bool tryGetFakeRpm(float &outRPM);
#endif

        float last_Error;
        bool homingFirstTrigger = false;
        unsigned long homingTriggerTime = 0;
        Motor motor;
        PulseCounter enginePulseCounter;
        BajaCan can;
        ControlMode controlMode = HOMING;
        float last_speed = 0.0f;
        portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED;
        Telemetry telemetry{};
#if FAKE_RPM_WAVE
        bool fakeRpmArmed = false;
        unsigned long fakeRpmEpochMs = 0;
#endif
};




#endif // CONTROLLER_H
