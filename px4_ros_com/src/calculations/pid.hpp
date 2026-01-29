#ifndef PID_H
#define PID_H

class PIDController
{
    double Kp; // Proportional gain
    double Ki; // Integral gain
    double Kd; // Derivative gain

    double previous_error;
    double integral;

public:
    PIDController(double p, double i, double d)
        : Kp(p), Ki(i), Kd(d), previous_error(0), integral(0) {}

    double calculate(double setpoint, double pv, double dt)
    {
        double error = setpoint - pv;

        // Proportional term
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

    double calculate(double error, double dt)
    {
        // Proportional term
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