% Physical parameters for the quadrotor plant.
% No MPC parameters are included here.

%% Physical parameters

Ix  = 0.0034;          % Roll inertia [kg*m^2]
Iy  = 0.0034;          % Pitch inertia [kg*m^2]
Iz  = 0.0060;          % Yaw inertia [kg*m^2]

m   = 0.698;           % Mass [kg]
g   = 9.81;            % Gravity [m/s^2]

Jtp = 1.302e-6;        % Rotor inertia [kg*m^2]
l   = 0.171;           % Arm length [m]

%% Motor and propeller parameters

Kf = 7.6184e-8*(60/(2*pi))^2;   % Thrust coefficient
Km = 2.6839e-9*(60/(2*pi))^2;   % Torque coefficient

%% Simulation sample time

Ts = 0.01;             % Plant sample time [s]

%% Motor speed limits

omega_min = 110*pi/3;  % Minimum motor speed [rad/s]
omega_max = 860*pi/3;  % Maximum motor speed [rad/s]

%% Hover calculation

% Weight of the drone
hover_thrust = m*g;

% Equal motor speed required for hover:
%
% hover_thrust = ct*(omega1^2 + omega2^2 + omega3^2 + omega4^2)
% hover_thrust = 4*ct*omega_hover^2

omega_hover = sqrt(hover_thrust/(4*Kf));

%% Hover control inputs

U1_hover = hover_thrust;
U2_hover = 0;
U3_hover = 0;
U4_hover = 0;

%% Initial hover state
%
% State:
% [u v w p q r x y z phi theta psi]'

initial_state = zeros(12,1);

%% Return values
%
% Keep the original order because the existing model uses constants{index}.

% constants = { ...
%     Ix, ...              % 1
%     Iy, ...              % 2
%     Iz, ...              % 3
%     m, ...               % 4
%     g, ...               % 5
%     Jtp, ...             % 6
%     Ts, ...              % 7
%     ct, ...              % 8
%     cq, ...              % 9
%     l, ...               % 10
%     omega_min, ...       % 11
%     omega_max, ...       % 12
%     omega_hover, ...     % 13
%     hover_thrust, ...    % 14
%     U1_hover, ...        % 15
%     U2_hover, ...        % 16
%     U3_hover, ...        % 17
%     U4_hover, ...        % 18
%     initial_state ...    % 19
% };
