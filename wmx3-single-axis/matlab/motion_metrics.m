function m = motion_metrics(x)
% Columns: cycle, cycle_ms, command, feedback, velocity, op_state, detail_op_state
if size(x, 2) ~= 7 || size(x, 1) < 2 || any(~isfinite(x(:))) || ...
        any(diff(x(:,1)) ~= 1) || any(x(:,2) ~= 1)
    error('wmx:trace', 'Expected consecutive, finite 1 ms samples.');
end
command = x(:,3);
feedback = x(:,4);
velocity = x(:,5);
start = find(velocity > 0, 1);
if isempty(start) || start == 1 || x(start,6) == 0
    error('wmx:start', 'Expected the start of a positive move.');
end
idle = find(x(start:end,6) == 0, 1) + start - 1;
if isempty(idle) || abs(command(idle) - 1000) > 1e-6 || any(x(idle:end,6) ~= 0)
    error('wmx:end', 'Expected one completed move to 1000.');
end

m.time = x(:,1) - x(start,1);
m.command = command;
m.feedback = feedback;
m.velocity = velocity;
m.error = command - feedback;
m.idleMs = m.time(idle);
m.peakVelocity = max(velocity(start:idle));
m.peakError = max(abs(m.error(start:idle)));

% Last entry into the band, with at least 20 ms of subsequent evidence.
outside = find(abs(feedback - 1000) > 1, 1, 'last');
m.bandMs = NaN;
if ~isempty(outside) && outside >= start && outside < numel(feedback)
    entry = outside + 1;
    if m.time(end) - m.time(entry) >= 20
        m.bandMs = m.time(entry);
    end
end
end
