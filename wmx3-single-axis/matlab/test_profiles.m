function test_profiles(folder)
r = compare_profiles(folder, false);
assert(isequal([r.baseline.idleMs r.speed.idleMs r.acceleration.idleMs], [350 318 300]));
assert(abs(r.speed.peakVelocity - 6269.53) < 0.01);
x = zeros(32,7);
x(:,1) = (1:32)';
x(:,2) = 1;
x(2:5,5:6) = 1;
x(6:end,3:4) = 1000;
x(8,4) = 998;
m = motion_metrics(x);
assert(m.bandMs == 7 && m.idleMs == 4);
m = motion_metrics(x(1:28,:));
assert(isnan(m.bandMs)); % 19 ms after re-entry
x(10,:) = [];
try
    motion_metrics(x);
    error('Missing cycle accepted');
catch err
    assert(strcmp(err.identifier, 'wmx:trace'));
end
end
