% ========================================================================
% Project: High-Speed Railways Automation using MATLAB
% File: generateSpeedProfile.m
% Author: Mobin Yousefi (GitHub: https://github.com/mobinyousefi-cs)
% Created: 2025-11-23
% Updated: 2025-11-23
% License: MIT License (see LICENSE file for details)
% ========================================================================
%
% Generates a reference speed profile for a high-speed train route:
%   - Accelerate from 0 to cruise speed
%   - Cruise
%   - Decelerate to zero at stations
%   - Repeat pattern for several stations
%
% Output struct 'profile' fields:
%   t          : [1 x N] time grid
%   v_ref      : [1 x N] reference speed at each time (m/s)
%   stationIdx : indices in t corresponding to station stops
%   stationPos : nominal station positions (m)
%
% ========================================================================

function profile = generateSpeedProfile(simConfig, params)

    dt   = simConfig.dt;
    t    = 0:dt:simConfig.totalTime;
    N    = numel(t);

    % Define nominal pattern parameters
    v_cruise  = 80;       % [m/s] cruise speed
    t_acc     = 60;       % [s] acceleration phase
    t_cruise  = 120;      % [s] cruise phase
    t_dec     = 60;       % [s] deceleration phase
    t_stop    = 30;       % [s] dwell time at station

    % Single-cycle duration (accel + cruise + decel + stop)
    T_cycle   = t_acc + t_cruise + t_dec + t_stop;

    v_ref = zeros(size(t));

    % Build periodic speed pattern (3 stations, approximately)
    for k = 1:N
        tau = mod(t(k), T_cycle);

        if tau <= t_acc
            % Linear acceleration 0 -> v_cruise
            v_ref(k) = v_cruise * (tau / t_acc);
        elseif tau <= t_acc + t_cruise
            % Cruise
            v_ref(k) = v_cruise;
        elseif tau <= t_acc + t_cruise + t_dec
            % Linear deceleration v_cruise -> 0
            tau_dec = tau - (t_acc + t_cruise);
            v_ref(k) = v_cruise * max(0, 1 - tau_dec / t_dec);
        else
            % Station stop (v_ref = 0)
            v_ref(k) = 0;
        end
    end

    % Estimate nominal station times: end of deceleration
    numCycles = floor(simConfig.totalTime / T_cycle);
    stationTimes = zeros(1, numCycles);
    for i = 1:numCycles
        stationTimes(i) = (i-1) * T_cycle + t_acc + t_cruise + t_dec;
    end

    % Map station times to indices
    stationIdx = zeros(size(stationTimes));
    for i = 1:numel(stationTimes)
        [~, idx] = min(abs(t - stationTimes(i)));
        stationIdx(i) = idx;
    end

    % For position-based station locations, we can approximate
    % using ideal kinematics (assuming perfect tracking). To keep
    % it simple here, we leave stationPos as a placeholder and let
    % evaluation compute actual stopping errors from simulation data.
    stationPos = nan(size(stationIdx)); %#ok<NASGU>

    profile.t          = t;
    profile.v_ref      = v_ref;
    profile.stationIdx = stationIdx;
    profile.stationPos = stationPos;  % not used directly, placeholder
end
