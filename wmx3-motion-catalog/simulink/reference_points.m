function reference_points(folder)
% Independent polynomial evaluation, without Simulink.
t = (0:500)' / 1000;
u = t / 0.5;
p = 200 * (10*u.^3 - 15*u.^4 + 6*u.^5);
write_points(folder, t, p);
end
