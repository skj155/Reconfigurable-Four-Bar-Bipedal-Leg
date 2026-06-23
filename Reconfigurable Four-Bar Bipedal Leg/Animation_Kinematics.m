% =========================================================================
% 5-Bar Kinematic Animation
% =========================================================================
clear; clc; close all;

%% 1. Mechanism Parameters
% Update these with your exact physical link lengths
L2 = 100; % Prismatic/Coupler link
L3 = 150; % Actuated link 2
L4 = 120; % Output link
L5 = 100; % Upper ground/coupler link
gamma = deg2rad(15); % Fixed offset angle

%% 2. Time and Trajectories 
% Simulating a cyclic sweeping motion for the two motors
t = linspace(0, 2*pi, 150); % 150 frames of animation

% Oscillate Motor 1 around 45 degrees (+/- 15 degrees)
th1_array = deg2rad(45) + deg2rad(15)*sin(t);

% Oscillate Motor 2 around 60 degrees (+/- 20 degrees)
th3_array = deg2rad(60) + deg2rad(20)*cos(t);

%% 3. Setup Figure Window
fig = figure('Name', '5-Bar Linkage Animation', 'Color', 'w');
axis equal;
grid on;
hold on;
xlabel('X Position');
ylabel('Y Position');
% Set axis limits wide enough to view the whole range of motion
xlim([-200, 250]);
ylim([-50, 300]);

%% 4. Animation Loop
for i = 1:length(t)
    th1 = th1_array(i);
    th3 = th3_array(i);

    % --- KINEMATICS ---
    % Calculate Freudenstein coefficients
    A = 2 * L4 * (L3 * cos(th3) - L5 * cos(th1 - gamma));
    B = 2 * L4 * (L3 * sin(th3) - L5 * sin(th1 - gamma));
    C = L3^2 + L5^2 + L4^2 - L2^2 - 2 * L3 * L5 * cos(th3 - th1 + gamma);

    % Check for invalid configuration
    K = -C / sqrt(A^2 + B^2);
    if abs(K) > 1
        title('INVALID CONFIGURATION: Links Broken!', 'Color', 'r');
        continue; % Skip drawing this broken frame
    end

    % Solve for th4 (Using assembly mode 1)
    phi = atan2(B, A);
    th4 = phi + acos(K); 

    % --- GEOMETRY / NODE POSITIONS ---
    % Origin (Foot/Ankle)
    P0 = [0, 0]; 
    
    % Route 1 to Top-Left Joint
    P_L3 = [L3*cos(th3), L3*sin(th3)]; % Upper-middle joint
    P_TL = [L3*cos(th3) - L5*cos(th1-gamma), L3*sin(th3) - L5*sin(th1-gamma)]; 
    
    % Route 2 to Right Joint
    P_R = [-L4*cos(th4), -L4*sin(th4)]; 

    % --- DRAWING ---
    cla; % Clear the previous frame
    
    % Draw the links
    plot([P0(1), P_L3(1)], [P0(2), P_L3(2)], 'b-', 'LineWidth', 3); % Link 3 (Motor 2)
    plot([P_L3(1), P_TL(1)], [P_L3(2), P_TL(2)], 'r-', 'LineWidth', 3); % Link 5
    plot([P0(1), P_R(1)], [P0(2), P_R(2)], 'm-', 'LineWidth', 3); % Link 4
    plot([P_R(1), P_TL(1)], [P_R(2), P_TL(2)], 'g-', 'LineWidth', 3); % Link 2
    
    % Draw the joints (pins)
    plot(P0(1), P0(2), 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'k'); % Ground Pin
    plot(P_L3(1), P_L3(2), 'ko', 'MarkerSize', 6, 'MarkerFaceColor', 'w');
    plot(P_TL(1), P_TL(2), 'ko', 'MarkerSize', 6, 'MarkerFaceColor', 'w');
    plot(P_R(1), P_R(2), 'ko', 'MarkerSize', 6, 'MarkerFaceColor', 'w');

    % Update Title and render
    title(sprintf('5-Bar Mechanism Animation | Frame %d', i), 'Color', 'k');
    drawnow;
    
    % Pause controls the playback speed
    pause(0.02); 
end