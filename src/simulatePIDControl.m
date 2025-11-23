% ========================================================================
% Project: High-Speed Railways Automation using MATLAB
% File: simulatePIDControl.m
% Author: Mobin Yousefi (GitHub: https://github.com/mobinyousefi-cs)
% Created: 2025-11-23
% Updated: 2025-11-23
% License: MIT License (see LICENSE file for details)
% ========================================================================
%
% Simulates closed-loop speed control using a PID controller.
%
% Output struct 'results' fields:
%   t          : time grid
%   x          : [2 x N] state history (position, speed)
%   v_ref      : reference speed
%   u          : control force (traction/braking)
%   e          : speed error (v_ref - v)
%
% ========================================================================

function results = simulatePIDControl(params, pidGains, profile, simConfig)

    dt = simConfig.dt;
    t  = profile.t;
    N  = numel(t);

    % Preallocate
    x       = zeros(2, N);   % position, speed
    u       = zeros(1, N);
    e       = zeros(1, N);
    v_ref   = profile.v_ref;

    % Initial conditions: starting at position 0, speed 0
    x(:,1)      = [0; 0];
    e_prev      = 0;
    int_e       = 0;

    % PID gains
    Kp = pidGains.Kp;
    Ki = pidGains.Ki;
    Kd = pidGains.Kd;

    % Saturation limits
    u_min = params.F_brk;
    u_max = params.F_max;

    % Main simulation loop
    for k = 1:N-1
        v       = x(2, k);
        e(k)    = v_ref(k) - v;
        int_e   = int_e + e(k) * dt;
        der_e   = (e(k) - e_prev) / dt;

        % PID control law
        u_raw   = Kp * e(k) + Ki * int_e + Kd * der_e;

        % Saturate control force
        u(k)    = max(u_min, min(u_max, u_raw));

        % Integrate train dynamics
        x(:, k+1) = trainStep(x(:, k), u(k), params, dt);

        % Update previous error
        e_prev = e(k);
    end
    e(N) = v_ref(N) - x(2, N);

    results.t     = t;
    results.x     = x;
    results.v_ref = v_ref;
    results.u     = u;
    results.e     = e;
    results.label = 'PID';
end
