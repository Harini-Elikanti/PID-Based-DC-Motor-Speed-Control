#include <stdio.h>

int main()
{
    /* Simulation parameters */
    double dt = 0.01;
    double T = 10.0;
    int steps = (int)(T / dt) + 1;

    /* Motor model */
    double K = 1.0;
    double tau = 0.5;

    /* PID gains */
    double Kp = 2.0;
    double Ki = 1.0;
    double Kd = 0.05;

    /* Desired speed */
    double reference = 100.0;

    /* Variables */
    double speed = 0.0;
    double error;
    double previous_error = 0.0;
    double integral = 0.0;
    double derivative;
    double control;

    int n;

    /* Open output file */
    FILE *file;

    file = fopen("E:\\PID-DC-Motor-Control\\Results\\pid_results.csv", "w");

    if (file == NULL)
    {
        printf("Error opening output file!\n");
        return 1;
    }

    fprintf(file, "time,reference,speed,control,error\n");

    /* PID control loop */

    for (n = 0; n < steps; n++)
    {
        double time = n * dt;

        /* Calculate error */
        error = reference - speed;

        /* Integral */
        integral = integral + error * dt;

        /* Derivative */
        derivative = (error - previous_error) / dt;

        /* PID equation */
        control = Kp * error
                + Ki * integral
                + Kd * derivative;

        /* Limit control to 8-bit PWM range */
        if (control > 255.0)
            control = 255.0;

        if (control < 0.0)
            control = 0.0;

        /* Motor model */
        speed = speed + dt *
                ((K * control - speed) / tau);

        /* Save results */
        fprintf(file, "%.2f,%.4f,%.4f,%.4f,%.4f\n",
                time,
                reference,
                speed,
                control,
                error);

        /* Update previous error */
        previous_error = error;
    }

    fclose(file);

    printf("PID simulation completed successfully.\n");
    printf("Results saved to pid_results.csv\n");

    return 0;
}
