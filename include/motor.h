#include <Arduino.h>
#include "DRV8462.h"
#include "encoder.h"
#include <string>


/** @brief Stepper motor wrapper for the DRV8462 driver and encoder feedback. */
class Motor {
    public:

        /** @brief Construct the motor and its subsystems. */
        Motor();

        /** @brief Initialize the driver and start the motor timer. */
        void init();

        /** @brief Enable the motor driver outputs. */
        void enable();

        /** @brief Disable the motor driver outputs. */
        void disable();

        /** @brief Read encoder-measured position expressed in motor steps.*/
        int getPosition();

        /** @brief Read the motor setpoint in motor steps.*/
        int getSetpoint();

        /**
        * @brief unused right now, review further!
        */
        void setPosition(int position);

        /** @brief Set the motor setpoint in motor steps.*/
        void setSetpoint(int position);

        /**
         @brief Create a log snapshot for serial telemetry.
         */
        std::string log();

        /**
         * @brief Read the driver fault register.
         */
        uint16_t getFault();

        /**
         * @brief Reset the home position to the provided step offset.
         */
        void setHome(int homePosition);
        
    private:

        /** @brief Start the FreeRTOS timer that drives motion updates. */
        void startTimer();

        /** @brief Motor control tick that applies acceleration/velocity limits. */
        void timerCallback();

        DRV8462 driver;
        Encoder encoder;
        int currentPosition = 0;                       // in units of steps
        int lastPosition = 0;                          // in units of steps, used to calculate velocity
        float currentVelocity = 0.0f;                  // in units of steps/s
        float stepAccumulator = 0.0f;                  // accumulates fractional steps for sub-step precision
        int setpointPosition = 0;                      // in units of steps
        static const int maxAcceleration_pos = 30000;  // max acceleration in steps/s^2
        static const int maxAcceleration_neg = 120000; // max acceleration in steps/s^2
        static const int maxVelocity = 80000;          // max velocity in steps/s
       
};
