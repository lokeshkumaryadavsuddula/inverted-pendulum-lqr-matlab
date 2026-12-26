clear; clc;

% Physical parameters
M = 1.0;                  % Cart mass (kg)
m = 0.2;                  % Pendulum mass (kg)
L = 0.6;                  % Total rod length (m)
l = L / 2;                % Centre-of-mass distance (m)
I = (1/12) * m * L^2;     % Rod inertia about centre of mass (kg*m^2)
g = 9.81;                 % Gravity (m/s^2)

% Linearised state-space model around the upright position.
% State vector: [x; x_dot; phi; phi_dot]
p = I * (M + m) + M * m * l^2;

A = [0, 1, 0, 0;
     0, 0, -(m^2 * g * l^2) / p, 0;
     0, 0, 0, 1;
     0, 0, (m * g * l * (M + m)) / p, 0];

B = [0;
     (I + m * l^2) / p;
     0;
     -(m * l) / p];

% LQR weights: prioritise pendulum angle, then cart position,
% while penalising excessive control force.
Q = diag([10, 1, 100, 10]);
R = 0.1;

% Solve the continuous algebraic Riccati equation using the
% Hamiltonian eigenvalue method.
H = [A, -B * (R \ B');
     -Q, -A'];

[V, D] = eig(H);
stable_idx = real(diag(D)) < 0;
U = V(:, stable_idx);
P = real(U(5:8, :) / U(1:4, :));
K = R \ (B' * P);

disp('LQR Gain Matrix K:');
disp(K);
