clc;
clear;
close all;

%% Simulation Parameters

dt = 0.01;              % Sampling time
T = 10;                 % Simulation time
t = 0:dt:T;

%% Motor Model Parameters

K = 1;                  % Motor gain
tau = 0.5;              % Motor time constant

%% PID Parameters

Kp = 2;
Ki = 1;
Kd = 0.05;

%% Desired Speed

reference = 100;        % Desired motor speed

%% Initialize Variables

speed = zeros(size(t));
error = zeros(size(t));
control = zeros(size(t));

integral = 0;
previous_error = 0;

%% PID Control Simulation

for n = 2:length(t)

    % Calculate error
    error(n) = reference - speed(n-1);

    % Integral term
    integral = integral + error(n)*dt;

    % Derivative term
    derivative = (error(n) - previous_error)/dt;

    % PID controller
    control(n) = Kp*error(n) + ...
                 Ki*integral + ...
                 Kd*derivative;

    % Limit control signal
    if control(n) > 255
        control(n) = 255;
    elseif control(n) < 0
        control(n) = 0;
    end

    % First-order DC motor model
    speed(n) = speed(n-1) + ...
        dt*((K*control(n) - speed(n-1))/tau);

    % Store previous error
    previous_error = error(n);

end

%% Plot Motor Speed

figure;

plot(t, reference*ones(size(t)), '--', 'LineWidth', 1.5);
hold on;

plot(t, speed, 'LineWidth', 1.5);

xlabel('Time (seconds)');
ylabel('Motor Speed');

title('PID-Based DC Motor Speed Control');

legend('Desired Speed', 'Motor Speed');

grid on;

%% Plot Control Signal

figure;

plot(t, control, 'LineWidth', 1.5);

xlabel('Time (seconds)');
ylabel('Control Input');

title('PID Controller Output');

grid on;
