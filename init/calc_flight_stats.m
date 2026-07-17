function [tij, dg, df] = calc_flight_stats(u, v, vd, vwx, vwy)
dx = v(1) - u(1);
dy = v(2) - u(2);
dg = hypot(dx, dy);
if dg == 0
    tij = 0; df = 0; return;
end
a = vd^2 - (vwx^2 + vwy^2);
b = dx*vwx + dy*vwy;
if a <= 0
    tij = inf; df = inf; return;
end
disc = b^2 + a*dg^2;
if disc < 0
    tij = inf; df = inf; return;
end
tij = (-b + sqrt(disc)) / a;
if tij <= 0
    tij = inf; df = inf; return;
end
df = vd * tij;
end