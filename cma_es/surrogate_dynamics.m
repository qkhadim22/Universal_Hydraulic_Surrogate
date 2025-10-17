function [tspan, Q] = surrogate_dynamics(Ts, w)
tspan  = 0:Ts:5;                   % Time period
N      = length(tspan);             % Number of steps

param  = Get_parameters_Patu();
s0 = 1.458017279750915;
g = param.g;
m = param.m;
k = param.k;                        
b = param.b;
x0= param.x_0;
q0 = [s0; 0.0; 0.0];
Q      = zeros(3, N);
Q(:,1) = q0;

for i = 2:N
    Q(:, i) = Rk4(@surrogate_eom, Ts, tspan(i), Q(:,i-1));
end


    function qp = surrogate_eom(t, q)

        s       = q(1);
        dots    = q(2);
        U       = q(3);
        Fs =  surrogate_force(w, s, dots, U, s0);
        qp = [
            dots
           (Fs-b*dots+k*(s-x0))/m,
         (uref_Tilt_train(t) - U) / w(end)];
    end
end