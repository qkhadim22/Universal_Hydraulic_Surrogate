function [tspan, x] = LFT_dynamics(Ts)
tspan  = 0:Ts:5;                   % Time period
N      = length(tspan);             % Number of steps
s0     = 1.458017279750915;         % 1.025512197071432;                       % Displacement of piston
ds     = 0;                         % Velocity of piston
U0     = 0;                         % Initial spool position
param  = Get_parameters_Patu();
FL     = -2.762472361031905e+03;     % 2.450573547037043e+04, -2.762472361031905e+03

p2     = 5.912297995027966e+06;                       % Pressure P3, ,5.912297995028126e+06
p1     = (FL+p2*param.C2_A2)/(param.C2_A1); %7.176879659708481e+06

x      = zeros(5,N);
x(:,1) = [s0;ds;p1;p2;U0];

for ii = 2:N
    x(:,ii) = Rk4(@LFT_eom, Ts,tspan(ii),x(:,ii-1));
end


function y = LFT_eom(t,x)

% System parameters
A1     = param.C2_A1;             % diameter of cylinder
A2     = param.C2_A2;       % diameter of piston
m      = param.m;                       % Mass
k      = param.k;                        
b      = param.b;
H      = param.H2;
l_cyl  = param.l_cy2;
g      = param.g;
Va1    = param.VA;
pP     = param.pP;
tau    = param.tau;         % Time constant: tau = 1/(2*pi*f@-45) = 0.0045 (Bode diagram)
x0     = param.x_0;

s      = x(1);                      % Displacement of piston
dots   = x(2);                      % Velocity of piston
p1     = x(3);                      % Pressure P1
p2     = x(4);                      % Pressure P2
U      = x(5);                      % Spool position

% s0     = 1.025512197071432;
% Step 01: Actuator acceleration
%1.1:  Actuator force
Fs     = p1*A1-p2*A2;

ddots  = (Fs-b*dots+k*(s-x0))/m; %(Tilt)

% Step 02: Derivatives of pressures p1,  p2 and p3

%2.1:   Finding the volumes
l1     = s - H;
l2     = l_cyl - l1;
V1     = Va1+A1*l1;
V2     = Va1+A2*l2;

%2.2:   Finding the effective Bulk modulus
[Be1,Be2]       = EffectiveBulkModulus(s, l1, l2);

%2.3:   Flow rates through directional control valve
[Qd1,Qd2] = DCV43(U,p1,p2);

dotp1  =  (Be1/V1)*(Qd1-A1*dots);
dotp2  =  (Be2/V2)*(A2*dots-Qd2);


Uref   = uref_Tilt_train(t);
dotU   = (Uref - U)/tau;


% Derivative of x = y
y(1)   = dots;
y(2)   = ddots;
y(3)   = dotp1;
y(4)   = dotp2;
y(5)   = dotU ;

y      = y(:);

end
end
