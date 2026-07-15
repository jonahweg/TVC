#pragma once

#include <cmath>
#include <algorithm>

/**
 * PID Controller for gimbal angle control
 * Implements a standard PID control law with anti-windup and output saturation
 */
class PIDController {
public:
    /**
     * @param kp Proportional gain
     * @param ki Integral gain
     * @param kd Derivative gain
     * @param dt Control loop time step (seconds)
     * @param output_min Minimum output value (saturation lower bound)
     * @param output_max Maximum output value (saturation upper bound)
     */
    PIDController(float kp, float ki, float kd, float dt, 
                  float output_min = -1.0f, float output_max = 1.0f);

    /**
     * Update the controller with a new error measurement
     * @param error Current error (setpoint - current_value)
     * @return Control output value
     */
    float update(float error);

    /**
     * Reset the controller state (integral and derivative terms)
     */
    void reset();

    /**
     * Set new PID gains
     */
    void setGains(float kp, float ki, float kd);

    /**
     * Set output saturation limits
     */
    void setOutputLimits(float min, float max);

    /**
     * Get the current integral term value
     */
    float getIntegralTerm() const { return integral_term_; }

    /**
     * Get the current derivative term value
     */
    float getDerivativeTerm() const { return derivative_term_; }

private:
    // Gains
    float kp_;
    float ki_;
    float kd_;

    // Time step
    float dt_;

    // State variables
    float integral_term_;
    float previous_error_;

    // Anti-windup
    float derivative_term_;

    // Output saturation
    float output_min_;
    float output_max_;

    // Flag for first update (to avoid derivative spike)
    bool first_update_;
};
