function build_trajectory(folder)
% Generate a Simulink model and export the simulated position signal.
model = 'wmx_position_500ms';
if bdIsLoaded(model) || exist([model '.slx'], 'file') || exist(fullfile(folder,'points.csv'),'file')
    error('Use a clean working folder and a new output directory.');
end
load_system('simulink');
new_system(model);
cleanup = onCleanup(@() close_system(model, 0));
set_param(model, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', '0.001', 'StartTime', '0', 'StopTime', '0.5', ...
    'ReturnWorkspaceOutputs', 'on');
add_block('simulink/Sources/Digital Clock', [model '/Time'], ...
    'SampleTime', '0.001', 'Position', [30 60 90 100]);
add_block('simulink/Math Operations/Gain', [model '/Normalize'], ...
    'Gain', '1/0.5', 'Position', [150 55 225 105]);
add_block('simulink/User-Defined Functions/Fcn', [model '/Position'], ...
    'Expr', '200*u^3*(10-15*u+6*u^2)', 'Position', [290 55 500 105]);
add_block('simulink/Sinks/To Workspace', [model '/Export'], ...
    'VariableName', 'pos', 'SaveFormat', 'Timeseries', ...
    'MaxDataPoints', 'inf', 'Decimation', '1', 'Position', [565 60 660 100]);
add_line(model, 'Time/1', 'Normalize/1');
add_line(model, 'Normalize/1', 'Position/1');
add_line(model, 'Position/1', 'Export/1');
save_system(model, [model '.slx']);
out = sim(model);
signal = out.get('pos');
write_points(folder, signal.Time, signal.Data);
end
