% ========================================================================
% Project: High-Speed Railways Automation using MATLAB
% File: designPIDController.m
% Author: Mobin Yousefi (GitHub: https://github.com/mobinyousefi-cs)
% Created: 2025-11-23
% Updated: 2025-11-23
% License: MIT License (see LICENSE file for details)
% ========================================================================
%
% Designs a PID controller for speed control.
% Here we use heuristic tuning based on a simplified first-order model.
% In practice, you would refine these gains using:
%   - System identification
%   - Ziegler-Nichols or other tuning rules
%   - Optimization methods (PSO, GA, etc.)
%
% Output struct 'pidGains':
%   Kp, Ki, Kd
%
% ========================================================================

function pidGains = designPIDController(params, profile, simConfig) %#ok<INUSD>

    % Very rough heuristic:
    %   - We want reasonably fast but smooth response.
    %   - Tune so that at cruise speed (~80 m/s), control is not overly aggressive.
    %
    % You can later expose these as design parameters or run an optimizer.

    Kp = 5e4;    % proportional gain
    Ki = 500;    % integral gain
    Kd = 1e5;    % derivative gain

    pidGains.Kp = Kp;
    pidGains.Ki = Ki;
    pidGains.Kd = Kd;
end
