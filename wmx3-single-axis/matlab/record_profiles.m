function results = record_profiles(confirmation)
% Explicit opt-in: three Simulation sessions, axis 0, target +1000.
if ~isunix || ismac || ~strcmp(confirmation, 'SIMULATION_AXIS_0')
    error('wmx:optIn', 'Requires Linux and explicit Simulation confirmation.');
end
previous = pwd;
restore = onCleanup(@() cd(previous));
cd(fileparts(mfilename('fullpath')));
status = system('./record.sh');
if status ~= 0
    error('wmx:record', 'Capture failed. Inspect capture/ before retrying.');
end
results = compare_profiles('capture');
end
