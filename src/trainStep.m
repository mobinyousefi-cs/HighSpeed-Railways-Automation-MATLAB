% ========================================================================
% Project: High-Speed Railways Automation using MATLAB
% File: trainStep.m
% Author: Mobin Yousefi (GitHub: https://github.com/mobinyousefi-cs)
% Created: 2025-11-23
% Updated: 2025-11-23
% License: MIT License (see LICENSE file for details)
% ========================================================================
%
% One integration step of the train longitudinal model using explicit Euler.
%
% State vector:
%   x(1) = position [m]
%   x(2) = speed    [m/s]
%
% Input:
%   u is the commanded traction/braking force [N], saturated in caller.
%
% ========================================================================

function x_next = trainStep(x, u, params, dt)
    % Unpack state
    pos = x(1);
    vel = x(2);

    % Compute resistive forces (rolling + viscous + aerodynamic)
    F_res = params.a0 + params.a1 * vel + params.a2 * vel.^2;

    % Effective net force
    F_net = u - F_res;

    % Longitudinal acceleration
    acc = F_net / params.m;

    % Integrate with explicit Euler
    vel_next = vel + acc * dt;
    vel_next = max(params.v_min, min(params.v_max, vel_next));  % enforce bounds

    pos_next = pos + vel_next * dt;

    x_next = [pos_next; vel_next];
end
