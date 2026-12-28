function write_points(folder, t, p)
% One position per millisecond, including the initial position.
ms = (0:500)';
t = t(:);
p = p(:);
if numel(t) ~= 501 || numel(p) ~= 501 || ~isreal(p) || ...
        any(~isfinite(t)) || any(~isfinite(p)) || any(abs(t * 1000 - ms) > 1e-7)
    error('Expected 501 finite samples at 0:0.001:0.5 seconds.');
end
if abs(p(1)) > 1e-9 || abs(p(end) - 200) > 1e-9
    error('Expected a move from 0 to 200.');
end
p([1 end]) = [0; 200];
file = fullfile(folder, 'points.csv');
if exist(file, 'file'), error('Refusing to overwrite points.csv'); end
if ~exist(folder, 'dir'), mkdir(folder); end
fid = fopen(file, 'w');
if fid == -1, error('Cannot create points.csv'); end
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, 'ms,position\n');
fprintf(fid, '%d,%.17g\n', [ms p]');
end
