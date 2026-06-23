% =========================================================================
% 5-Bar Kinematic Solver: Freudenstein, Singularities, & Loop Closure
% =========================================================================
clear; clc; close all;

%% 1. Define Mechanism Parameters
% Replace these with the actual measured lengths of your physical links (in mm or cm)
L2 = 100; % Prismatic link (or fixed distance if slider is locked)
L3 = 150; % Actuated link 2
L4 = 120; % Output link
L5 = 100; % Upper ground/coupler link

% Fixed offset angle (in radians)
gamma = deg2rad(15); 

%% 2. Define Actuator Inputs (The 2 Degrees of Freedom)
% These are the angles driven by your two motors
theta1_deg = 45; 
theta3_deg = 60; 

% Convert to radians for MATLAB trig functions
th1 = deg2rad(theta1_deg);
th3 = deg2rad(theta3_deg);

%% 3. Rearrange Freudenstein into A*cos(th4) + B*sin(th4) + C = 0
% We derived these constants by grouping the th4 terms from the expanded RHS
A = 2 * L4 * (L3 * cos(th3) - L5 * cos(th1 - gamma));
B = 2 * L4 * (L3 * sin(th3) - L5 * sin(th1 - gamma));
C = L3^2 + L5^2 + L4^2 - L2^2 - 2 * L3 * L5 * cos(th3 - th1 + gamma);

%% 4. Check for Invalid Configuration
% Calculate K to see if the links can physically connect
K = -C / sqrt(A^2 + B^2);

if abs(K) > 1
    error('INVALID CONFIGURATION: The mechanism cannot assemble at these input angles. Links are either too short or tearing apart.');
end

%% 5. Solve for Theta 4 (Two Possible Assembly Modes)
% Define the phase shift angle phi
phi = atan2(B, A);

% Solve for the two possible solutions (+/- arccos(K))
th4_sol1 = phi + acos(K);
th4_sol2 = phi - acos(K);

% For this example, we will proceed with the first assembly mode. 
% You can change this to th4_sol2 depending on your physical elbow-up/down setup.
th4 = th4_sol1;

%% 6. Check for Singularities (Jacobian Determinant)
% Calculate det(J) = L3*L4*sin(theta4 - theta3)
det_J = L3 * L4 * sin(th4 - th3);

% Define a tolerance (e.g., if it's within 5 degrees of a lockup)
singularity_tol = 0.087; % roughly sin(5 degrees)

if abs(det_J) < (L3 * L4 * singularity_tol)
    warning('SINGULARITY WARNING: The mechanism is dangerously close to a dead-center lockup. Mechanical advantage is approaching zero.');
end

%% 7. Solve for Theta 2 using original Loop Closure Equations
% L2*cos(th2) = L3*cos(th3) - L5*cos(th1 - gamma) + L4*cos(th4)
% L2*sin(th2) = L3*sin(th3) - L5*sin(th1 - gamma) + L4*sin(th4)

X_comp = L3 * cos(th3) - L5 * cos(th1 - gamma) + L4 * cos(th4);
Y_comp = L3 * sin(th3) - L5 * sin(th1 - gamma) + L4 * sin(th4);

% Use atan2 to find the correct quadrant for theta 2
th2 = atan2(Y_comp, X_comp);

%% 8. Display the Results
fprintf('--- Kinematic Solver Results ---\n');
fprintf('Inputs:\n');
fprintf('  Theta 1 (Motor 1) : %.2f deg\n', rad2deg(th1));
fprintf('  Theta 3 (Motor 2) : %.2f deg\n', rad2deg(th3));
fprintf('\nOutputs:\n');
fprintf('  Theta 4 (Passive) : %.2f deg  [Mode 1]\n', rad2deg(th4_sol1));
fprintf('  Theta 4 (Passive) : %.2f deg  [Mode 2]\n', rad2deg(th4_sol2));
fprintf('  Theta 2 (Coupler) : %.2f deg\n', rad2deg(th2));
fprintf('\nDiagnostics:\n');
fprintf('  K-Value           : %.4f (Must be between -1 and 1)\n', K);
fprintf('  Jacobian Det      : %.2f (Approaching 0 = Singularity)\n', det_J);
fprintf('--------------------------------\n');