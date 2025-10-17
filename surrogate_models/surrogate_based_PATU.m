function [tspan, Q] = surrogate_based_PATU(Ts, poptim1, poptim2)
    tspan                       = 0:Ts:10;                  % Time period
    N                           = length(tspan);             % Number of steps
   [param]                      = Get_parameters_Patu();
[bodies,joints,pos,param_bod]   = Get_bodies_PATU_model_semi();
tau1                            = poptim1(8);
tau2                            = poptim2(8);

s10                              = 1.025512197071432;         % 0.248559429004260
s20                              = 1.458017279750915;        % -1.270190637213273


% x0, xp0, u0
q0                              = [0.248559429004260; -1.270190637213273; 0.0;0.0; 0.0; 0.0];

Q                               = zeros(6, N); % position, velocity and voltage
Q(:,1)                          = q0;


for k = 2:N
    Q(:, k) = Rk4(@ode_hydraulics_u, Ts, tspan(k), Q(:,k-1));
end
    
    function qp = ode_hydraulics_u(t, q)
        xp_1        = q(3);
        xp_2        = q(4);
       
        w1          = q(5);
        w2          = q(6);

      xpp = Acceleration_PATU(q,t, s10, s20,joints,param,param_bod,pos,bodies);

        qp = [xp_1
              xp_2
              xpp
            (uref_1(t) - w1) / tau1
            (uref_2(t) - w2) / tau2];
    end


   function a_out = Acceleration_PATU(q,t, s10, s20, joints,param,param_bod,pos,bodies)


%%%%%%%%%% Coordinates:Position and Velocity%%%%%%%%%%%%%
   z_i  = q(1:2);
  dz_i  = q(3:4);
[z,dz]  = fun_constraintposition_semi_PATU(t,z_i,dz_i,...
                               joints,param,param_bod); % Relative coordinates
    phi = [z(1), z(1)+z(2), z(1)+z(2)+z(3), z(1)+z(4)]; % Global z 
   dphi = [dz(1), dz(1)+dz(2), dz(1)+dz(2)+dz(3), dz(1)+dz(4)];  % Global dz

[R_i,dRi,rj] = Recursive_position_PATU(phi,dphi,param_bod);   %R_i =g, dRi=dg, rj= r

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%% Mass matrix, quadratic vector and gravity force ******
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
M_bar  = zeros(12,12);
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

Qhy               = hydraulic_surrogate_force_vec(q,R_i,phi,dRi,dphi,pos,s10, s20);
Qhy_bar           = D_matrix'*(Qhy);% add mass
    T             = Path_matrix_Patu();
    Rd            = Rd_function_PATU(rj);
    d             = d_vec_function_PATU(dphi,rj);
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    %%%%%%% Constraint equations closed loop ******
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    [~,Cz, Gzdz]  = Constraint_closed_loop_quations_PATU_semi(dz,R_i,phi,dphi,Rd,d,joints); 
    %%%%%%%%%%%%%%%%%%%%%%%%%%%
    %%%%%%% Solve EOM CP ******
    %%%%%%%%%%%%%%%%%%%%%%%%%%%
    Czd           = Cz(:,[2  3]);           
    Czi           = Cz(:,[1  4]);   
    Rz            = [1 0;
                    -Czd^(-1)*Czi;
                    0 1]; 
    B             = [0;
                    -Czd^(-1)*Gzdz;
                    0];
    
    SysmL         = Rz.'*Rd.'*(T'*M_bar*T)*Rd*Rz; % First part of Eq. (16)
    SysmR         = Rz.'*Rd.'*T'*(Qv_bar+Qg_bar+Qhy_bar)-Rz.'*Rd.'*T'*M_bar*T*(d+Rd*B); % First part of Eq. (16)
 
a_out             = SysmL\SysmR;
a_out             = a_out(:);
   end

function [Q_hyd] = hydraulic_surrogate_force_vec(q,R,phi,dR,dphi,pos,s10, s20)

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Lift cylinder surrogate %%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
R1 = R(:,1);        %g1
phi1 = phi(1);      %z1
dR1 = dR(:,1);      %global dg1
dphi1 = dphi(1);    % gloabl dz1 

I_til = [0 -1;1 0];
 I_2   = [1 0;0 1];    

 Rot_A1 = [cos(phi1) -sin(phi1);
          sin(phi1) cos(phi1)];

R_ex1 = R1 + Rot_A1*pos.bar_hy1_up_1;
dR_ex1 = dR1 + dphi1*Rot_A1*I_til*pos.bar_hy1_up_1;
R_ex0 = pos.bar_hy1_up_0;
dR_ex0 = [0; 0];
s1       = sqrt((R_ex1-R_ex0)'*(R_ex1-R_ex0));
dots1    = (R_ex1-R_ex0)'*(dR_ex1-dR_ex0)/s1;

e_dir1 = (R_ex1-R_ex0)/norm(s1);
  Fs1 = surrogate_force(poptim1, s1, dots1, q(5), s10);

  F1 = Fs1*e_dir1;
  L_e1 = [I_2 Rot_A1*I_til*pos.bar_hy1_up_1]; 
  Qe_1 = L_e1'*F1;


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%% Tilt cylinder surrogate ***
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
R2          = R(:,2);
phi2        = phi(2);
dR2         = dR(:,2);
dphi2       = dphi(2);
R_ex12      = R1 + Rot_A1*pos.bar_hy2_up_1;
dR_ex12     = dR1 + dphi1*Rot_A1*I_til*pos.bar_hy2_up_1;
L_e12       = [I_2 Rot_A1*I_til*pos.bar_hy2_up_1];
Rot_A2      = [cos(phi2) -sin(phi2);
                sin(phi2) cos(phi2)];
R_ex2       = R2 + Rot_A2*pos.bar_hy2_up_2;
dR_ex2      = dR2 + dphi2*Rot_A2*I_til*pos.bar_hy2_up_2;
L_e2        = [I_2 Rot_A2*I_til*pos.bar_hy2_up_2];
s2          = sqrt((R_ex2-R_ex12)'*(R_ex2-R_ex12));
dots2       = (R_ex2-R_ex12)'*(dR_ex2-dR_ex12)/s2;
e_dir2      = (R_ex2-R_ex12)/norm(s2);
Fs2         = surrogate_force(poptim2, s2, dots2, q(6), s20); 
F2          = Fs2*e_dir2;

%Generalized global actuator forces
Qe_2 = L_e2'*F2;
Qe_12 = -L_e12'*F2;

Q_hyd = [Qe_1+Qe_12;
     Qe_2;
    zeros(6,1)];
end



end