function results = compare_profiles(folder, draw)
% Offline analysis. Does not connect to WMX3.
if nargin < 2, draw = true; end
names = {'baseline', 'speed', 'acceleration'};
colors = [0.07 0.32 0.66; 0.84 0.31 0.06; 0.02 0.53 0.39];
fprintf('Profile         Idle(ms)  Band(ms)  Peak speed  Max abs error\n');
for k = 1:3
    file = fullfile(folder, [names{k} '.csv']);
    fid = fopen(file, 'r');
    if fid < 0, error('wmx:file', 'Cannot read %s', file); end
    header = fgetl(fid);
    fclose(fid);
    if ~strcmp(header, 'cycle,cycle_ms,command,feedback,velocity,op_state,detail_op_state')
        error('wmx:header', 'Unexpected CSV header in %s', file);
    end
    if exist('OCTAVE_VERSION', 'builtin')
        x = dlmread(file, ',', 1, 0, 'emptyvalue', NaN);
    else
        x = readmatrix(file, 'NumHeaderLines', 1);
    end
    m = motion_metrics(x);
    results.(names{k}) = m;
    fprintf('%-14s %8d %9g %11.2f %14.2f\n', names{k}, ...
        m.idleMs, m.bandMs, m.peakVelocity, m.peakError);
end
if ~draw, return; end
figure('Color','w','Position',[40 40 1000 820]);
for panel = 1:3
    subplot(3,1,panel);
    hold on;
    for k = 1:3
        m = results.(names{k});
        if panel == 1
            plot(m.time, m.command, '-', 'Color', colors(k,:), 'LineWidth', 1.6);
            plot(m.time, m.feedback, ':', 'Color', colors(k,:), 'LineWidth', 1);
        elseif panel == 2
            plot(m.time, m.velocity, 'Color', colors(k,:), 'LineWidth', 1.6);
        else
            plot(m.time, m.error, 'Color', colors(k,:), 'LineWidth', 1);
        end
    end
    grid on;
    xlim([-5 370]);
    if panel == 1
        ylabel('Position');
        title('Command (solid) and feedback (dotted)');
    elseif panel == 2
        ylabel('Command velocity');
        legend({'Baseline','2x speed','2x acceleration'}, 'Location','northeast');
    else
        ylabel('Command - feedback');
        xlabel('Time from first positive velocity (ms)');
    end
end
end
