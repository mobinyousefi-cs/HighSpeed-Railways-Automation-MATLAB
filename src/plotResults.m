% ========================================================================
% Project: High-Speed Railways Automation using MATLAB
% File: plotResults.m
% Author: Mobin Yousefi (GitHub: https://github.com/mobinyousefi-cs)
% Created: 2025-11-23
% Updated: 2025-11-23
% License: MIT License (see LICENSE file for details)
% ========================================================================
%
% Plots and compares PID and Fuzzy control results:
%   - Speed tracking vs time
%   - Control input (traction/braking) vs time
%   - Position vs time
%
% ========================================================================

function plotResults(pidResults, fuzzyResults, profile)

    t       = profile.t;
    v_ref   = profile.v_ref;

    % ----- Figure 1: Speed tracking -------------------------------------
    figure('Name', 'Speed Tracking');
    plot(t, v_ref, 'k--', 'LineWidth', 1.5); hold on;
    plot(t, pidResults.x(2, :), 'b-', 'LineWidth', 1.5);
    plot(t, fuzzyResults.x(2, :), 'r-', 'LineWidth', 1.5);
    grid on;
    xlabel('Time [s]');
    ylabel('Speed [m/s]');
    title('Train Speed Tracking');
    legend('Reference', 'PID', 'Fuzzy', 'Location', 'Best');

    % ----- Figure 2: Control input --------------------------------------
    figure('Name', 'Control Input');
    plot(t, pidResults.u, 'b-', 'LineWidth', 1.2); hold on;
    plot(t, fuzzyResults.u, 'r-', 'LineWidth', 1.2);
    grid on;
    xlabel('Time [s]');
    ylabel('Control force [N]');
    title('Control Input (Traction / Braking)');
    legend('PID', 'Fuzzy', 'Location', 'Best');

    % ----- Figure 3: Position vs time -----------------------------------
    figure('Name', 'Train Position');
    plot(t, pidResults.x(1, :), 'b-', 'LineWidth', 1.5); hold on;
    plot(t, fuzzyResults.x(1, :), 'r-', 'LineWidth', 1.5);
    grid on;
    xlabel('Time [s]');
    ylabel('Position [m]');
    title('Train Longitudinal Position');
    legend('PID', 'Fuzzy', 'Location', 'Best');
end
