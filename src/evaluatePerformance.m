% ========================================================================
% Project: High-Speed Railways Automation using MATLAB
% File: evaluatePerformance.m
% Author: Mobin Yousefi (GitHub: https://github.com/mobinyousefi-cs)
% Created: 2025-11-23
% Updated: 2025-11-23
% License: MIT License (see LICENSE file for details)
% ========================================================================
%
% Evaluates control performance:
%   - RMSE of speed tracking
%   - Maximum overshoot in speed
%   - Stopping error at station times (position deviations)
%
% ========================================================================

function metrics = evaluatePerformance(results, profile, controllerLabel) %#ok<INUSD>

    v      = results.x(2, :);
    v_ref  = profile.v_ref(:).';
    t      = results.t;
    x_pos  = results.x(1, :);

    % Speed error
    e_v = v_ref - v;

    % RMSE of speed
    metrics.rmseSpeed = sqrt(mean(e_v.^2));

    % Overshoot (positive: speed higher than reference)
    overshoot = v - v_ref;
    metrics.maxOvershoot = max(overshoot);

    % Stopping accuracy at station indices
    stationIdx = profile.stationIdx;
    numStations = numel(stationIdx);

    if numStations > 0
        stopPos = x_pos(stationIdx);

        % Ideal stopping reference: assume monotonically increasing stops;
        % we approximate ideal stop positions as observed positions under
        % ideal behavior. For this evaluation, we simply measure position
        % change around the stop instant to estimate residual motion.
        %
        % Here we define stopping error as distance moved within a small
        % window around station time, which represents parking fault.

        win = 5; % samples ± around station index
        stopError = zeros(1, numStations);

        for i = 1:numStations
            idx = stationIdx(i);
            i1  = max(1, idx - win);
            i2  = min(numel(t), idx + win);

            pos_segment = x_pos(i1:i2);
            stopError(i) = max(pos_segment) - min(pos_segment);
        end

        metrics.meanStopError = mean(stopError);
        metrics.maxStopError  = max(stopError);
        metrics.stopError     = stopError;
    else
        metrics.meanStopError = NaN;
        metrics.maxStopError  = NaN;
        metrics.stopError     = [];
    end

    metrics.t   = t;
    metrics.v   = v;
    metrics.v_ref = v_ref;
end
