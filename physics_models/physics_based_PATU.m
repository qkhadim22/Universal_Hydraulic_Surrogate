function [tspan, x] = physics_based_PATU(Ts)

    
    tspan                       = 0:Ts:10;                   % Time period
    N                           = length(tspan);             % Number of steps
   [param]                       = Get_parameters_Patu();
[bodies,joints,pos,param_bod]   = Get_bodies_PATU_model_semi();

    p1                          = 1.294523311813369e+07;      % Pressure P2,1.294523311813369e+07
    p2                          = 1.311240290878084e+07;      % Pressure P3,1.431390812534696e+07
    p3                          = 4.780503480752360e+06;      % Pressure P2,4.780503480752360e+06
    p4                          = 7.818067135460909e+06;      % Pressure P3,7.477028535636445e+06
     x                          = zeros(10,N);
  x(:,1)                        = [0.248559429004260;-1.270190637213273;0;0;
                                     p1;p2;p3;p4;0;0];
for k = 2:N

 x(:, k)    = Rk4(@eom, Ts,tspan(k),x(:, k-1));
      
end


function dy = eom(t,x)

z_i             = x(1:2);
dz_i            = x(3:4);
p_hyd           = x(5:8);
U1              = x(9);
U2              = x(10);
tau             = 30e-3;

[z,dz] = fun_constraintposition_semi_PATU(t,z_i,dz_i,joints,param,param_bod); % Relative coordinates


phi = [z(1), z(1)+z(2), z(1)+z(2)+z(3), z(1)+z(4)]; % Global z 
dphi = [dz(1), dz(1)+dz(2), dz(1)+dz(2)+dz(3), dz(1)+dz(4)];  % Global dz

[R_i,dRi,rj] = Recursive_position_PATU(phi,dphi,param_bod);   %R_i =g, dRi=dg, rj= r

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%% Mass matrix, quadratic vector and gravity force ******
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
M_bar = zeros(12,12);
Qv_bar = zeros(12,1);
Qg_bar = zeros(12,1);

for i = 1:length( bodies)
    D_i = Di_Matrix_rigid(i,R_i);
    e_i = ei_Vector_rigid(i,R_i,dphi);
    Mi = [bodies(i).m 0 0;
        0 bodies(i).m 0;
        0 0 bodies(i).J]; 
    Qvi = zeros(3,1);
    Qgi = [0 -bodies(i).m*param.g 0]';
    
    M_bar(3*(i-1)+1:3*i,3*(i-1)+1:3*i) = D_i'* Mi*D_i; %Equation 92 in Dopaico paper
    Qv_bar(3*(i-1)+1:3*i,1) = D_i'*(Qvi-Mi*e_i);       %Equation 93 in Dopaico paper
    Qg_bar(3*(i-1)+1:3*i,1) = D_i'*Qgi;               
    D_matrix(3*(i-1)+1:3*i,3*(i-1)+1:3*i)=D_i; 
end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%% Hydralic PATU ******
%%%%%%%%%%%%%%%%%%%%%%%%%%%%
[Qhy, dp_hyd] = hydraulic_force_vec(R_i,phi,dRi,dphi,p_hyd,param,U1,U2,pos);

% Q_wei = External_weight(phi,param,pos); % add mass

Qhy_bar       = D_matrix'*(Qhy);% add mass
    T             = Path_matrix_Patu();
    Rd            = Rd_function_PATU(rj);
    d             = d_vec_function_PATU(dphi,rj);
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    %%%%%%% Constraint equations closed loop ******
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    [C,Cz, Gzdz] = Constraint_closed_loop_quations_PATU_semi(dz,R_i,phi,dphi,Rd,d,joints); % ??????????? check jacobian matrices
    %%%%%%%%%%%%%%%%%%%%%%%%%%%
    %%%%%%% Solve EOM CP ******
    %%%%%%%%%%%%%%%%%%%%%%%%%%%
    Czd = Cz(:,[2  3]);           
    Czi = Cz(:,[1  4]);   
    Rz = [1 0;
         -Czd^(-1)*Czi;
         0 1]; 
    B = [0;
         -Czd^(-1)*Gzdz;
         0];
    
    SysmL = Rz.'*Rd.'*(T'*M_bar*T)*Rd*Rz; % First part of Eq. (16)
    SysmR = Rz.'*Rd.'*T'*(Qv_bar+Qg_bar+Qhy_bar)-Rz.'*Rd.'*T'*M_bar*T*(d+Rd*B); % First part of Eq. (16)
 
ddz_i = SysmL\SysmR;
Uref1 = uref_1(t);
Uref2 = uref_2(t);

dU1   = (Uref1 - U1)/tau;
dU2   = (Uref2 - U2)/tau;


dy(1:2,1) = dz_i;
dy(3:4,1) = ddz_i;
dy(5:8,1) = dp_hyd;
dy(9,1)   = dU1;
dy(10,1)  = dU2;
dy        = dy(:);
end


function [Q_hyd, p_hyd_dot] = hydraulic_force_vec(R,phi,dR,dphi,p_hyd,param,U1,U2,pos)

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%% Lift Hydralic force *******
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
p1 = p_hyd(1);
p2 = p_hyd(2);
R1 = R(:,1);    %g1
phi1 = phi(1);  %z1
dR1 = dR(:,1);  %global dg1
dphi1 = dphi(1);% gloabl dz1 
A1     = param.C1_A1;
A2     = param.C1_A2;
Fc     = param.Fc;
Fs     = param.Fs;
vs     = param.vs;
sig2   = param.sig2;
%%%% Hydralic force
I_2 = [1 0;0 1];
I_til = [0 -1;1 0];
     
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%% Caculate the s and dots *****
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%% End on body 1
Rot_A1 = [cos(phi1) -sin(phi1);sin(phi1) cos(phi1)];
R_ex1 = R1 + Rot_A1*pos.bar_hy1_up_1;
dR_ex1 = dR1 + dphi1*Rot_A1*I_til*pos.bar_hy1_up_1;

%%%%% End on ground 0
R_ex0 = pos.bar_hy1_up_0;
dR_ex0 = [0; 0];

%%%%% s and ds
s1 = sqrt((R_ex1-R_ex0)'*(R_ex1-R_ex0));
dots1 = (R_ex1-R_ex0)'*(dR_ex1-dR_ex0)/s1;
e_dir1 = (R_ex1-R_ex0)/s1;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%% Actuator forces ******
%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%%%%% Friction forces in cylinders
F_mu_1= (Fc*tanh(4*(abs(dots1)/vs))+(Fs-Fc)*((abs(dots1)/vs)/.....
    ((1/4)*(abs(dots1)/vs)^2+3/4)^2))*sign(dots1)+sig2*dots1*tanh(4);

%%%%%  Actuator forces in Cylinders
Fh1   = p1*A1-p2*A2-0*F_mu_1;
F1 = Fh1*e_dir1;

%%%%%  Generalized global actuator forces

L_e1 = [I_2 Rot_A1*I_til*pos.bar_hy1_up_1]; %???????
Qe_1 = L_e1'*F1;

Va1    = param.VA;
Vb1    = param.VA;
% Derivatives of pressures
[p1_dot,p2_dot] = Deri_pressure_calculation_lift_Cylinder(param, U1,p1,p2,s1,dots1,Va1,Vb1,A1,A2);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%% Tilt Hydralic force *******
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
p3 = p_hyd(3);
p4 = p_hyd(4);
R2 = R(:,2);
phi2 = phi(2);
dR2 = dR(:,2);
dphi2 = dphi(2);
%%%% Hydralic force

R_ex12 = R1 + Rot_A1*pos.bar_hy2_up_1;
dR_ex12 = dR1 + dphi1*Rot_A1*I_til*pos.bar_hy2_up_1;
L_e12 = [I_2 Rot_A1*I_til*pos.bar_hy2_up_1];

%%%%% End on ground 2
Rot_A2 = [cos(phi2) -sin(phi2);   sin(phi2) cos(phi2)];
R_ex2 = R2 + Rot_A2*pos.bar_hy2_up_2;
dR_ex2 = dR2 + dphi2*Rot_A2*I_til*pos.bar_hy2_up_2;
L_e2 = [I_2 Rot_A2*I_til*pos.bar_hy2_up_2];

%%%%% s and ds
s2 = sqrt((R_ex2-R_ex12)'*(R_ex2-R_ex12));
dots2 = (R_ex2-R_ex12)'*(dR_ex2-dR_ex12)/s2;
e_dir2 = (R_ex2-R_ex12)/s2;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%% Actuator forces ******
%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%%%%% Friction forces in cylinders
F_mu_2= (Fc*tanh(4*(abs(dots2)/vs))+(Fs-Fc)*((abs(dots2)/vs)/.....
    ((1/4)*(abs(dots2)/vs)^2+3/4)^2))*sign(dots2)+sig2*dots2*tanh(4);

%%%%%  Actuator forces in Cylinders
Fs2   = p3*A1-p4*A2-0*F_mu_2;
F2 = Fs2*e_dir2;

%%%%%  Generalized global actuator forces
Qe_2 = L_e2'*F2;
Qe_12 = -L_e12'*F2;

Va1    = param.VB;
Vb1    = param.VB;
% Derivatives of pressures
[p3_dot,p4_dot] = Deri_pressure_calculation_tilt_Cylinder(param, U2,p3,p4,s2,dots2,Va1,Vb1,A1,A2);


Q_hyd = [Qe_1+Qe_12;
     Qe_2;
    zeros(6,1)];

p_hyd_dot = [p1_dot;
            p2_dot;
            p3_dot;
            p4_dot];
end

function [p1_dot,p2_dot] = Deri_pressure_calculation_lift_Cylinder(param, U1,p1,p2,s1,dots1,Va1,Vb1,A1,A2)

[Qd1,Qd2] = DCV43(U1,p1,p2);

l1 = s1 - param.H1;
l2 = param.l_cyl - l1;

Vh1        = Va1+A1*l1;
Vh2        = Vb1+A2*l2;

% Calculate the effective bulk modulus
[Be1,Be2]     = EffectiveBulkModulus(s1, l1, l2); %-0.82

% Derivatives of pressures
p1_dot         = (Be1)/(Vh1)*(Qd1-A1*dots1);       % dotp_1
p2_dot         = (Be2)/(Vh2)*(A2*dots1-Qd2);       % dotp_2
end


function [p3_dot,p4_dot] = Deri_pressure_calculation_tilt_Cylinder(param, U2,p3,p4,s2,dots2,Va1,Vb1,A1,A2)

[Qd3,Qd4] = DCV43(U2,p3,p4);

l1 = s2 - param.H2;
l2 = param.l_cy2 - l1;

Vh1        = Va1+A1*l1;
Vh2        = Vb1+A2*l2;

% Calculate the effective bulk modulus
[Be1,Be2]     = EffectiveBulkModulus(s2, l1, l2);

% Derivatives of pressures
p3_dot         = (Be1)/(Vh1)*(Qd3-A1*dots2);       % dotp_3
p4_dot         = (Be2)/(Vh2)*(A2*dots2-Qd4);       % dotp_4

end

end