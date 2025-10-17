function [param] = Get_parameters_Patu()

param.ndof = 1;
param.nqdof = 3;
param.tot_dof = 2;
param.Index_ind = [1 4];
param.Index_dep = [2 3];

param.g = 9.81;
param.mu=1; %
param.m=100; % 2100.865(Lift), 100 (Tilt)
% param.k=1917.5; %2089.68748117,1917.5
% param.b=2000; %

% param.s0     = 1.025512197071432;         % 1.025512197071432;                       % Displacement of piston

%2.286782157289595e+03,5.024098699006723e+03

param.k=2.286782157289595e+03; %(5.014905737492045e+03: Tilt),2.286782157289595e+03,2.286522149172030e+03,3.802901830645977e+03
param.b=8350; %8350 (Lift), 6000 (Tilt)
param.x_0=250e-3;
%% Hydraulic param for simulation
param.pP       =  100.00e5;                                                      % Volume of line between DCV and rod side of cylinder 2 (line 3)
param.tau      = 30e-3;
param.CvA      = 2.138e-8;
param.p_t      = 1e5;
param.Bh      = 700e6;
param.Bc      = 2.1000e+11;
param.Bo      = 1650e6;


%Cylinder 1 for lift
D1             = 80e-3;
d1             = 35e-3;
param.S_A1    =  (pi/4)*(D1)^2;                                                   % Cylinder side area ( Cylinder#01)
param.S_A2    =  param.S_A1-(d1)^2; 

param.C1_A1    =  (pi/4)*(100e-3)^2;                                                   % Cylinder side area ( Cylinder#01)
param.C1_A2    =  param.C1_A1-(pi/4)*(56e-3)^2;                                   % Piston side area  ( Cylinder#01)
param.H1       =  535e-3; % max piston position

%Cylinder 1 for tilt
param.C2_A1    =  (pi/4)*(100e-3)^2;                                                   % Cylinder side area ( Cylinder#01)
param.C2_A2    =  param.C2_A1-(pi/4)*(56e-3)^2;                                   % Piston side area  ( Cylinder#01)

% Volumes between DCV and ports of Cylinder 1
param.VA       =  pi/4*(12.7e-3)^2*1.5;                                                      % Volume of line between DCV and rod side of cylinder 2 (line 3)
param.VB       =  pi/4*(12.7e-3)^2*2;                                                      % Volume of line between DCV and rod side of cylinder 2 (line 3)
param.Be_o     =  900e6;                                                              % Oil bulk modulus

%%%%%%%%%%
param.Fc       =  210;  % 210, 1500
param.Fs       =  300;  % 830, 2000
param.sig2     =  330;  % 330, 5000
param.vs       =  5e-3;
param.V_aLift  = 0.025e-3;
param.V_aTilt  = 0.01e-3;

param.H1 = 535e-3;
param.l_cyl = 0.820;

param.H2 = 780e-3;
param.l_cy2 = 1.050;



