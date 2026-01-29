#ifndef PID_H
#define PID_H

/**
 * @brief PID Controller implementation for drone control
 *
 * PID formula: output = Kp*error + Ki*∫error*dt + Kd*(error-prev_error)/dt
 * - Proportional (P): Reacts to current error
 * - Integral (I): Eliminates steady-state error (accumulates over time)
 * - Derivative (D): Predicts future error, dampens oscillations
 */
class PIDController
{
    double Kp; // Proportional gain - how aggressively to respond to current error
    double Ki; // Integral gain - how much to correct accumulated error
    double Kd; // Derivative gain - how much to dampen rate of change

    double previous_error; // Last error value for derivative calculation
    double integral;       // Accumulated error over time

public:
    /**
     * @brief Construct a new PID Controller
     * @param p Proportional gain (Kp)
     * @param i Integral gain (Ki)
     * @param d Derivative gain (Kd)
     */
    PIDController(double p, double i, double d)
        : Kp(p), Ki(i), Kd(d), previous_error(0), integral(0) {}

    /**
     * @brief Calculate PID output with setpoint and measured value
     * @param setpoint Target value (where you want to be)
     * @param pv Process variable (current measured value)
     * @param dt Time step in seconds
     * @return Control output
     *
     * Example: If velocity is 2 m/s and you want 0 m/s:
     *          setpoint=0, pv=2, error=-2 (need to slow down)
     */
    double calculate(double setpoint, double pv, double dt)
    {
        // Calculate error: how far we are from target
        double error = setpoint - pv;

        // Proportional term: respond to current error
        double P_out = Kp * error;

        // Integral term: accumulate error over time (fights steady-state offset)
        integral += error * dt;
        double I_out = Ki * integral;

        // Derivative term: rate of change (dampens oscillation)
        double derivative = (error - previous_error) / dt;
        double D_out = Kd * derivative;

        // Calculate total output
        double output = P_out + I_out + D_out;

        // Remember current error for next time derivative calculation
        previous_error = error;

        return output;
    }

    /**
     * @brief Calculate PID output with pre-calculated error
     * @param error Pre-calculated error value
     * @param dt Time step in seconds
     * @return Control output
     */
    double calculate(double error, double dt)
    {
        // Proportional term: respond to current error
        double P_out = Kp * error;

        // Integral term
        integral += error * dt;
        double I_out = Ki * integral;

        // Derivative term
        double derivative = (error - previous_error) / dt;
        double D_out = Kd * derivative;

        // Calculate total output
        double output = P_out + I_out + D_out;

        // Remember current error for next time derivative calculation
        previous_error = error;

        return output;
    }
};

#endif /* PID_H */

/*
int main()
{
    // DJ's choice of PID parameters
    double Kp = 0.1;
    double Ki = 0.01;
    double Kd = 0.05;

    PIDController pidController(Kp, Ki, Kd);

    // Setpoint - the DJ's desired speed
    double setpoint = 100;
    // Measured value - the current dancefloor speed
    double measuredValue = 0;

    // Let the music play - control loop for 100 beats
    for (int i = 0; i < 100; ++i)
    {
        double controlSignal = pidController.calculateControlSignal(setpoint, measuredValue);
        measuredValue += controlSignal; // Simulating the dancefloor speed change
        std::cout << "Beat: " << i + 1 << ", Dancefloor Speed: " << measuredValue << std::endl;
    }

    return 0;
}
*/