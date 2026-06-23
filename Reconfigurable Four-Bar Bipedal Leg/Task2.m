clc; clear; close all;

%% ================= TRIANGLE GEOMETRY =================

L1 = 1.0;            % AB
LAC = 0.9;           % AC
alpha = deg2rad(50); % angle between AB and AC

% ---- Compute gamma and BC using function ----
[gamma, BC] = compute_gamma(L1, LAC, alpha);

fprintf('Gamma = %.2f deg\n', rad2deg(gamma));
fprintf('BC (L5) = %.4f\n', BC);

%% ================= LINK DEFINITIONS =================

L3 = 1.2;    % CE (your definition)
L4 = 1.0;    % DE
L5 = BC;     % BC computed from triangle ✅

L2_values = [0.8, 1.0, 1.2];   % extendable link

theta1_all = linspace(0, 2*pi, 800);

colors = ['r','g','b'];

figure;
hold on; grid on; axis equal;
title('Foot Trajectory (Final Correct Model)');

%% ================= MAIN LOOP =================

for k = 1:length(L2_values)

    L2 = L2_values(k);

    foot_x = [];
    foot_y = [];

    theta3_guess = 0;

    for i = 1:length(theta1_all)

        theta1 = theta1_all(i);

        % Input assumption
        theta2 = theta1;

        % YOUR REQUIRED RELATION
        theta5 = theta1 - (pi + gamma);

        %% ===== LOOP CLOSURE (YOUR EXACT EQUATION) =====
        func = @(th3) ...
        (L2*cos(theta2) - L3*cos(th3) + L5*cos(theta1 - gamma))^2 + ...
        (L2*sin(theta2) - L3*sin(th3) + L5*sin(theta1 - gamma))^2 ...
        - L4^2;

        try
            theta3 = fsolve(func, theta3_guess,...
                optimoptions('fsolve','Display','off'));
        catch
            continue;
        end

        theta3_guess = theta3;

        %% ===== Solve theta4 =====
        X = L2*cos(theta2) - L3*cos(theta3) + L5*cos(theta1 - gamma);
        Y = L2*sin(theta2) - L3*sin(theta3) + L5*sin(theta1 - gamma);

        theta4 = atan2(Y, X);

        %% ===== INVALID CONFIG CHECK =====
        R = sqrt(X^2 + Y^2);

        if (R > (L4 + 1e-3)) || (R < abs(L4 - 1e-3))
            continue
        end

        %% ===== SINGULARITY CHECK =====
        if abs(sin(theta4 - theta3)) < 0.01
            continue
        end

        %% ===== JOINT POSITIONS =====

        A = [0 0];

        B = [L1*cos(theta1), L1*sin(theta1)];

        % BC (fixed direction from triangle)
        C = B + [L5*cos(theta1 - gamma), L5*sin(theta1 - gamma)];

        D = B + [L2*cos(theta2), L2*sin(theta2)];

        E = D + [L4*cos(theta4), L4*sin(theta4)];

        foot_x(end+1) = E(1);
        foot_y(end+1) = E(2);

        %% ===== ANIMATION (middle L2 only) =====
        if k == 2

            cla;

            plot(foot_x, foot_y, 'k--','LineWidth',1.5); hold on;

            plot([A(1) B(1)], [A(2) B(2)], 'r','LineWidth',2);
            plot([B(1) C(1)], [B(2) C(2)], 'b','LineWidth',2);
            plot([B(1) D(1)], [B(2) D(2)], 'g','LineWidth',2);
            plot([D(1) E(1)], [D(2) E(2)], 'k','LineWidth',2);

            scatter([A(1),B(1),C(1),D(1),E(1)],...
                    [A(2),B(2),C(2),D(2),E(2)],40,'filled');

            axis equal;
            xlim([-2.5 2.5]); ylim([-2.5 2.5]);
            title('Animation (Final Model)');
            drawnow;
        end
    end

    %% ===== PERFORMANCE METRICS =====

    stride = max(foot_x) - min(foot_x);
    clearance = max(foot_y);
    step_height = max(foot_y) - min(foot_y);

    fprintf('\nL2 = %.2f\n', L2);
    fprintf('Stride = %.4f\n', stride);
    fprintf('Clearance = %.4f\n', clearance);
    fprintf('Step Height = %.4f\n', step_height);

    plot(foot_x, foot_y, colors(k), 'LineWidth',2);
end

legend('Trajectory','L2=0.8','L2=1.0','L2=1.2');

%% ================= FUNCTION =================

function [gamma, BC] = compute_gamma(L1, LAC, alpha)

    % Compute BC
    BC = sqrt(L1^2 + LAC^2 - 2*L1*LAC*cos(alpha));

    % Compute gamma
    cos_gamma = (L1^2 + BC^2 - LAC^2) / (2 * L1 * BC);

    % Safety clamp
    cos_gamma = max(min(cos_gamma,1),-1);

    gamma = acos(cos_gamma);

end