clc;
clear;
close all;

%% Read C simulation results

data = readtable('E:\PID-DC-Motor-Control\Results\pid_results.csv');

t_c = data.time;
reference_c = data.reference;
speed_c = data.speed;
control_c = data.control;

%% MATLAB simulation parameters

dt = 0.01;
T = 10;

t = 0:dt:T;

%% Motor model

K = 1;
tau = 0.5;

%% PID parameters

Kp = 2;
Ki = 1;
Kd = 0.05;

%% Desired speed

reference = 100;

%% Initialize

speed = zeros(size(t));
error = zeros(size(t));
control = zeros(size(t));

integral = 0;
previous_error = 0;

%% MATLAB PID simulation

for n = 2:length(t)

    error(n) = reference - speed(n-1);

    integral = integral + error(n)*dt;

    derivative = (error(n) - previous_error)/dt;

    control(n) = Kp*error(n) + ...
                 Ki*integral + ...
                 Kd*derivative;

    % Limit control signal

    if control(n) > 255
        control(n) = 255;
    elseif control(n) < 0
        control(n) = 0;
    end

    % Motor model

    speed(n) = speed(n-1) + ...
        dt*((K*control(n) - speed(n-1))/tau);

    previous_error = error(n);

end

%% Compare C and MATLAB motor speed

figure;

plot(t_c, speed_c, 'LineWidth', 1.5);

hold on;

plot(t, speed, '--', 'LineWidth', 1.5);

plot(t, reference*ones(size(t)), ':', 'LineWidth', 1.5);

xlabel('Time (seconds)');
ylabel('Motor Speed');

title('C vs MATLAB PID Motor Speed');

legend('C Implementation', ...
       'MATLAB Implementation', ...
       'Desired Speed');

grid on;

%% Compare control signals

figure;

plot(t_c, control_c, 'LineWidth', 1.5);

hold on;

plot(t, control, '--', 'LineWidth', 1.5);

xlabel('Time (seconds)');
ylabel('Control Input');

title('C vs MATLAB PID Control Output');

legend('C Implementation', ...
       'MATLAB Implementation');

grid on;
