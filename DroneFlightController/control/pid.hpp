#ifndef PID_HPP
#define PID_HPP

class PID {
public:
    /** 
     * @brief Construct a new PID object
     * 
     * @param kp Proportional gain
     * @param ki Integral gain
     * @param kd Derivative gain
     * @param max_integral Integral windup limit (absolute value)
     */
    PID(double kp, double ki, double kd, double max_integral = 0.0);

    /**
     * @brief Compute control output
     * 
     * @param setpoint Desired value
     * @param measured Current measured value
     * @param dt Time step in seconds
     * @return double Control signal
     */
    double compute(double setpoint, double measured, double dt);

    void reset();

private:
    double kp_;
    double ki_;
    double kd_;
    double max_integral_;

    double integral_error_;
    double prev_measured_;
};

#endif // PID_HPP
