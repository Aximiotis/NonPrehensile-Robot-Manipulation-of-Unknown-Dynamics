function cineq = contactConstraints(X, U, l, h)

cineq = [];

Np = size(X,1);
Nc = size(U,1);

for k = 1:Np

    uk = min(k, Nc);

    s1 = U(uk,1);
    s2 = U(uk,2);

    % ONLY bounds (no geometry!)
    cineq = [cineq;
        s1 - l/2;
       -s1 - l/2;

        s2 - h/2;
       -s2 - h/2];
end

end