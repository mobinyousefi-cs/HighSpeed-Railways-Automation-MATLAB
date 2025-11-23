% ========================================================================
% Project: High-Speed Railways Automation using MATLAB
% File: main.m
% Author: Mobin Yousefi (GitHub: https://github.com/mobinyousefi-cs)
% Created: 2025-11-23
% Updated: 2025-11-23
% License: MIT License (see LICENSE file for details)
% ========================================================================
%
% Main script for simulating a high-speed rail automation system using:
%   1) PID speed controller
%   2) Fuzzy speed controller (rule-based, no toolbox required)
%
% The train is modeled as a simple longitudinal dynamic system.
% We simulate a route with multiple stations, analyze speed tracking,
% stopping accuracy, and compare PID vs fuzzy control.
%
% ========================================================================

clear; clc; close all;

%% Add project path (if running from project root)
if ~contains(path, 'src')
    addpath(genpath('src'));
end

%% Simulation configuration
simConfig.dt          = 0.05;      % [s] simulation step
simConfig.totalTime   = 600;       % [s] total simulation time
simConfig.saveResults = false;     % set true to save MAT in results/
simConfig.resultsDir  = fullfile('results');

%% Train physical parameters (simplified longitudinal model)
params.m      = 4.0e5;   % [kg] mass of train (e.g., 400 tons)
params.F_max  = 1.5e6;   % [N] maximum traction force
params.F_brk  = -2.0e6;  % [N] maximum (emergency) braking force
params.a0     = 5e3;     % [N] constant resistance term
params.a1     = 500;     % [N/(m/s)] viscous resistance
params.a2     = 5;       % [N/(m/s)^2] aerodynamic resistance

% Safety / comfort constraints
params.v_max  = 90;      % [m/s] max speed (~324 km/h)
params.v_min  = 0.0;     % [m/s] no negative speed

%% Generate reference speed profile for route with stations
profile = generateSpeedProfile(simConfig, params);

%% Design PID speed controller
pidGains = designPIDController(params, profile, simConfig);

%% Simulate PID control
pidResults = simulatePIDControl(params, pidGains, profile, simConfig);

%% Simulate fuzzy rule-based control
fuzzyParams = struct();
fuzzyResults = simulateFuzzyControl(params, fuzzyParams, profile, simConfig);

%% Evaluate performance
metricsPID   = evaluatePerformance(pidResults, profile, 'PID');
metricsFuzzy = evaluatePerformance(fuzzyResults, profile, 'Fuzzy');

%% Print metrics to command window
fprintf('================ PERFORMANCE SUMMARY ================\n');
fprintf('PID Controller:\n');
fprintf('  RMSE speed tracking     : %.3f m/s\n', metricsPID.rmseSpeed);
fprintf('  Max speed overshoot     : %.3f m/s\n', metricsPID.maxOvershoot);
fprintf('  Mean stopping error     : %.3f m\n',  metricsPID.meanStopError);
fprintf('  Max stopping error      : %.3f m\n\n', metricsPID.maxStopError);

fprintf('Fuzzy Controller:\n');
fprintf('  RMSE speed tracking     : %.3f m/s\n', metricsFuzzy.rmseSpeed);
fprintf('  Max speed overshoot     : %.3f m/s\n', metricsFuzzy.maxOvershoot);
fprintf('  Mean stopping error     : %.3f m\n',  metricsFuzzy.meanStopError);
fprintf('  Max stopping error      : %.3f m\n',  metricsFuzzy.maxStopError);
fprintf('====================================================\n');

%% Plot and compare results
plotResults(pidResults, fuzzyResults, profile);

%% Save results if requested
if simConfig.saveResults
    if ~exist(simConfig.resultsDir, 'dir')
        mkdir(simConfig.resultsDir);
    end
    timestamp = datestr(now, 'yyyymmdd_HHMMSS');
    outFile   = fullfile(simConfig.resultsDir, ...
        ['hsr_automation_results_' timestamp '.mat']);
    save(outFile, 'params', 'pidGains', 'profile', ...
        'pidResults', 'fuzzyResults', 'metricsPID', 'metricsFuzzy', 'simConfig');
    fprintf('Results saved to: %s\n', outFile);
end
