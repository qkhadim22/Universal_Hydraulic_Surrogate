function fit = cmaesfun(hydraulic_params, vars)
Ts = vars.Ts;
tt = vars.tt;
xt = vars.xt;

% l0 = 1.025512197071432-0.825512197071432; %438e-3+1.025512197071432
l0 = 1.458017279750915-1.458017279750915; %438e-3+1.025512197071432
[~, xm] = surrogate_dynamics(Ts, hydraulic_params);


N = length(tt);


% Position+Velcoity (Cost function)
fit = (sum(abs(xt(1,:) - xm(1, :))) / N)+ (sum(abs(xt(2,:) - xm(2, :))) / N);

end

