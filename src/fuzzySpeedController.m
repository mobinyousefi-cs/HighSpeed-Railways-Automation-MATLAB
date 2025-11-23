% ========================================================================
% Project: High-Speed Railways Automation using MATLAB
% File: fuzzySpeedController.m
% Author: Mobin Yousefi (GitHub: https://github.com/mobinyousefi-cs)
% Created: 2025-11-23
% Updated: 2025-11-23
% License: MIT License (see LICENSE file for details)
% ========================================================================
%
% Rule-based fuzzy-like speed controller.
% It uses error (e) and delta error (de) to generate a control force u.
%
% The implementation is lightweight and does not require the Fuzzy
% Logic Toolbox. It approximates fuzzy reasoning with piecewise
% linear memberships and a simple rule base.
%
% Inputs:
%   e     : speed error (v_ref - v)
%   de    : derivative of speed error
%   params: struct with fields (optional):
%       u_max    : max traction force [N]
%       u_min    : max braking force [N] (negative)
%       scale_e  : scaling factor for error
%       scale_de : scaling factor for delta error
%       scale_u  : scaling factor for output
%
% ========================================================================

function u = fuzzySpeedController(e, de, params)

    % Default parameters
    if ~isfield(params, 'u_max'),    params.u_max = 1.5e6; end
    if ~isfield(params, 'u_min'),    params.u_min = -2.0e6; end
    if ~isfield(params, 'scale_e'),  params.scale_e  = 1/40;  end  % normalize
    if ~isfield(params, 'scale_de'), params.scale_de = 1/20;  end
    if ~isfield(params, 'scale_u'),  params.scale_u  = 1e6;   end

    % Normalize inputs
    en  = params.scale_e  * e;
    den = params.scale_de * de;

    % Clamp normalized values
    en  = max(-1, min(1, en));
    den = max(-1, min(1, den));

    % Linguistic labels:
    %   Negative (N), Zero (Z), Positive (P)
    % Memberships: triangular at -1, 0, +1

    mu_e.N = triMF(en, -1, -1, 0);
    mu_e.Z = triMF(en, -1, 0, 1);
    mu_e.P = triMF(en, 0, 1, 1);

    mu_de.N = triMF(den, -1, -1, 0);
    mu_de.Z = triMF(den, -1, 0, 1);
    mu_de.P = triMF(den, 0, 1, 1);

    % Output linguistic values for u (normalized):
    %   Strong Brake (SB) : -1
    %   Mild Brake (MB)   : -0.5
    %   Zero (Z)          : 0
    %   Mild Throttle (MT): +0.5
    %   Strong Throttle(ST):+1
    %
    % Rule base (heuristic):
    %   If e is P (too slow) and de is N (closing gap) => MT
    %   If e is P and de is Z/P => ST
    %   If e is Z and de is N => MB
    %   If e is Z and de is Z => Z
    %   If e is Z and de is P => MT
    %   If e is N (too fast) and de is N/Z/P => braking actions

    % Compute firing strengths for each rule and weighted output
    [u_norm, w_sum] = deal(0, 0);

    % Helper to accumulate rules
    function addRule(mu_rule, u_label)
        u_val = u_label;           % normalized output
        w     = mu_rule;           % firing strength
        u_norm = u_norm + w * u_val; %#ok<NASGU>
        w_sum  = w_sum  + w;       %#ok<NASGU>
    end

    % Use nested functions to keep workspace; trick: use handle
    acc.u_norm = 0;
    acc.w_sum  = 0;
    function accumulate(mu_rule, u_label)
        acc.u_norm = acc.u_norm + mu_rule * u_label;
        acc.w_sum  = acc.w_sum  + mu_rule;
    end

    % === Define rules ===
    % 1) e = P, de = N -> MT
    accumulate(min(mu_e.P, mu_de.N), +0.5);

    % 2) e = P, de = Z -> ST
    accumulate(min(mu_e.P, mu_de.Z), +1.0);

    % 3) e = P, de = P -> ST
    accumulate(min(mu_e.P, mu_de.P), +1.0);

    % 4) e = Z, de = N -> MB (train is too fast / approaching stop)
    accumulate(min(mu_e.Z, mu_de.N), -0.5);

    % 5) e = Z, de = Z -> Z
    accumulate(min(mu_e.Z, mu_de.Z), 0.0);

    % 6) e = Z, de = P -> MT
    accumulate(min(mu_e.Z, mu_de.P), +0.5);

    % 7) e = N, de = N -> SB
    accumulate(min(mu_e.N, mu_de.N), -1.0);

    % 8) e = N, de = Z -> MB
    accumulate(min(mu_e.N, mu_de.Z), -0.5);

    % 9) e = N, de = P -> MB
    accumulate(min(mu_e.N, mu_de.P), -0.5);

    % Defuzzify (weighted average)
    if acc.w_sum > 1e-6
        u_norm_out = acc.u_norm / acc.w_sum;
    else
        u_norm_out = 0;
    end

    % Scale to physical force
    u = u_norm_out * params.scale_u;

    % Apply saturation
    u = max(params.u_min, min(params.u_max, u));
end

% --- Local membership function (triangular) ------------------------------
function mu = triMF(x, a, b, c)
    % Triangular membership function with support [a, c] and peak at b.
    if a == b
        % Left-shoulder
        if x <= b
            mu = 1;
        elseif x >= c
            mu = 0;
        else
            mu = (c - x) / (c - b);
        end
    elseif b == c
        % Right-shoulder
        if x >= b
            mu = 1;
        elseif x <= a
            mu = 0;
        else
            mu = (x - a) / (b - a);
        end
    else
        if x <= a || x >= c
            mu = 0;
        elseif x == b
            mu = 1;
        elseif x > a && x < b
            mu = (x - a) / (b - a);
        else
            mu = (c - x) / (c - b);
        end
    end
end
