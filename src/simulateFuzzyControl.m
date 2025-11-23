% ========================================================================
% Project: High-Speed Railways Automation using MATLAB
% File: simulateFuzzyControl.m
% Author: Mobin Yousefi (GitHub: https://github.com/mobinyousefi-cs)
% Created: 2025-11-23
% Updated: 2025-11-23
% License: MIT License (see LICENSE file for details)
% ========================================================================
%
% Simulates closed-loop speed control using a rule-based fuzzy controller.
%
% Output struct 'results' fields:
%   t          : time grid
%   x          : [2 x N] state history (position, speed)
%   v_ref      : reference speed
%   u          : control force (traction/braking)
%   e          : speed error (v_ref - v)
%
% ========================================================================

function results = simulateFuzzyControl(params, fuzzyParams, profile, simConfig)

    dt = simConfig.dt;
    t  = profile.t;
    N  = numel(t);

    % Preallocate
    x       = zeros(2, N);   % position, speed
    u       = zeros(1, N);
    e       = zeros(1, N);
    v_ref   = profile.v_ref;

    % Initial conditions
    x(:,1)  = [0; 0];
    e_prev  = 0;

    % Provide physical saturation limits to controller
    fuzzyParams.u_max = params.F_max;
    fuzzyParams.u_min = params.F_brk;

    % Main simulation loop
    for k = 1:N-1
        v      = x(2, k);
        e(k)   = v_ref(k) - v;
        de     = (e(k) - e_prev) / dt;

        % Fuzzy-like control law
        u(k)   = fuzzySpeedController(e(k), de, fuzzyParams);

        % Integrate train dynamics
        x(:, k+1) = trainStep(x(:, k), u(k), params, dt);

        e_prev = e(k);
    end
    e(N) = v_ref(N) - x(2, N);

    results.t     = t;
    results.x     = x;
    results.v_ref = v_ref;
    results.u     = u;
    results.e     = e;
    results.label = 'Fuzzy';
end
