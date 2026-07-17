function E = turn_energy(path)
P_TURN     = 225.0;
OMEGA_TURN = 2.1;
E = 0;
n = size(path, 1);
for k = 2:n-1
    v1 = path(k,:)   - path(k-1,:);
    v2 = path(k+1,:) - path(k,:);
    n1 = norm(v1);
    n2 = norm(v2);
    if n1 == 0 || n2 == 0, continue; end
    cosT  = dot(v1,v2) / (n1*n2);
    theta = acos(max(-1.0, min(1.0, cosT)));
    E = E + P_TURN * theta / OMEGA_TURN;
end
end