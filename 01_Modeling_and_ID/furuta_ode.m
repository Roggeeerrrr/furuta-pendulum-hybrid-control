function dx = furuta_ode(~, x, tau, p)
    th1  = x(2);
    dth0 = x(3);
    dth1 = x(4);

    s1 = sin(th1);
    c1 = cos(th1);
    s2 = sin(2 * th1);

    M = [p.J0_hat + p.J_sin2 * s1^2,  -p.C_coup * c1;
        -p.C_coup * c1,                p.J1_hat];

    rhs = [tau - p.b0 * dth0 - p.J_sin2 * s2 * dth0 * dth1 - p.C_coup * s1 * dth1^2;
           p.m1 * p.g * p.l1 * s1 - p.b1 * dth1 + 0.5 * p.J_sin2 * s2 * dth0^2];

    ddq = M \ rhs;
    dx  = [dth0; dth1; ddq(1); ddq(2)];
end
