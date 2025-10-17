function [bodies,joints,pos,param_bod] = Get_bodies_PATU_model_semi()

% Body 1
m1              = 143.663;
L1              = 2.872114579252893;
g1x             = 1.229248;
g1y             = 0.055596;
I1_zz           = 110.45281;

% Body 2
m2              = 11.524039;
L2              = 0.449659115508889;
g2x             = 0.257068;
g2y             = 0.004;
I2_zz           = 0.268644;

% Body 3
m3              = 7.900191;
L3              = 0.478343284248181;
g3x             = 0.212792;
g3y             = 0;
I3_zz           = 0.216772;

% Body 4 and payload
m4              = 141.942729+15.939880;   % Tilt boom mass
mL              = 50*0;                    %Payload mass 465, 
L4              = 1.970+0.33;             % X distance from the closed loop
Lcx             = 0.09500000000000;       % Y distance from the closed loop
Lcy             = -0.24;
g4x             = 0.659935;               % X-center of mass: tilt boom
g4y             = 0.251085;               % Y-center of mass: tilt boom
gLx             = 1.970-Lcx;              % X-center of mass: Payload
gLy             = 220e-3;                 % Y-center of mass: Payload 
gcx             = (m4*g4x+mL*gLx)/(m4+mL);% X-center of mass: Parallel axis theorem 
gcy             = (m4*g4y+mL*gLy)/(m4+mL);
I4_zz           = 67.053707;  % distance^2*m
IL_zz           = (1/12)*(mL)*((0.25)^2+(0.25)^2);

Ic_zz           = I4_zz+m4*(g4x-gcx)^2+m4*(g4y-gcy)^2+IL_zz+mL*(gLx-gcx)^2 +mL*(gLy-gcy)^2;

%%
mass_all        = [m1       m2            m3               m4+mL];   
L_Length        = [L1       L2            L3                L4];
Inertia_all     = [I1_zz    I2_zz        I3_zz            Ic_zz]; 
nb              = length(L_Length);

for i = 1:nb
    bodies(i).L1 = L_Length(i);
    bodies(i).J = Inertia_all(i); %Inertia_all(i);%1/12*bodies(i).L1^2
    bodies(i).m = mass_all(i);
end


param_bod.u1_bar_j1_o1x = g1x;
param_bod.u1_bar_j1_o1y = g1y;
param_bod.u1_bar_j1_j2x = 2690/1000; 
param_bod.u1_bar_j1_j2y = 6.592554/1000;    
param_bod.u2_bar_j2_o2x = g2x;
param_bod.u2_bar_j2_o2y = g2y;
param_bod.u2_bar_j2_j3x = 0.45;         
param_bod.u2_bar_j2_j3y = 0;
param_bod.u3_bar_j3_o3x = g3x;          
param_bod.u3_bar_j3_o3y = g3y;
param_bod.u1_bar_j1_j4x = 2880.080943/1000;
param_bod.u1_bar_j1_j4y = 0e-3;
param_bod.u4_bar_j4_o4x = gcx;
param_bod.u4_bar_j4_o4y = gcy;
%  

joints(1).type = 'revolute';
joints(1).ibody = 3;
joints(1).jbody = 4;
joints(1).bar_ibody = [L3-g3x; -g3y];%[bodies(joints(1).ibody).L1/2; 0];
joints(1).bar_jbody = [-gcx-Lcx;-gcy-Lcy];%[-0.9749; -0.0269];
                        
pos.bar_hy1_up_1 = [0.3025-g1x; -0.105 - g1y+0.0705];
pos.bar_hy1_up_0 = [0.26 -1.054186751000000+0.0705]';

pos.R0 = [0.2697;-1.6067];

pos.bar_hy2_up_1 = [1.263-g1x; 0.206702194 - g1y];%[-0.1673 0.1858]';
pos.bar_hy2_up_2 = [460.227402/1000-g2x 7.0/1000-g2y]';
pos.bar_weig_4 = [1970.2/1000-0.754827; % add mass
10.565/1000+0.003897];


% % Body 4 and payload
% m4              = 141.942729+15.939880;
% mL              = 464;                 %lift mass 465, 
% L4              = 1.970+0.33;
% Lcx             = 0.10500000000000;
% Lcy             = -0.24;
% g4x             = 0.659935;
% g4y             = 0.251085;
% gLx             = 1.970-Lcx;
% gLy             = 250e-3;
% gcx             = (m4*g4x+mL*gLx)/(m4+mL);
% gcy             = (m4*g4y+mL*gLy)/(m4+mL);
% I4_zz           = 67.053707;  % distance^2*m
% IL_zz           = (1/12)*(mL)*((gLx+0.25/2-gcx)^2+(-gLy+0.25/2-gcy)^2);
% 
% %%
% mass_all        = [m1       m2            m3               m4+mL];   
% L_Length        = [L1       L2            L3                L4];
% Inertia_all     = [I1_zz    I2_zz        I3_zz            I4_zz+IL_zz]; 
% nb              = length(L_Length);
% 
% for i = 1:nb
%     bodies(i).L1 = L_Length(i);
%     bodies(i).J = Inertia_all(i); %Inertia_all(i);%1/12*bodies(i).L1^2
%     bodies(i).m = mass_all(i);
% end
% 
% % % param_bod.u1_bar_j1_o1x = 1.229248;
% % % param_bod.u1_bar_j1_o1y = 0.055596;
% % % param_bod.u1_bar_j1_j2x = 2690/1000;
% % % param_bod.u1_bar_j1_j2y = 6.592554/1000;
% % param_bod.u2_bar_j2_o2x = g3x;
% % param_bod.u2_bar_j2_o2y = g3y;
% % param_bod.u2_bar_j2_j3x = 42.5/100;
% % param_bod.u2_bar_j2_j3y = 0;
% % param_bod.u3_bar_j3_o3x = 0.257068;
% % param_bod.u3_bar_j3_o3y = 0.004;
% % param_bod.u1_bar_j1_j4x = 2880.080943/1000;
% % param_bod.u1_bar_j1_j4y = 0;
% % % param_bod.u4_bar_j4_o4x = 0.754827;
% % % param_bod.u4_bar_j4_o4y = -0.003897+0.245574;
% % % param_bod.u4_bar_j4_o4x = 0.03+1.6547;
% % % param_bod.u4_bar_j4_o4y = 0.248+0.0057; 
% % % param_bod.u4_bar_j4_jendx = 2208.057/1000-0.754827;
% % % param_bod.u4_bar_j4_jendy = 10.565/1000+0.003897;
% 
% 
% param_bod.u1_bar_j1_o1x = g1x;
% param_bod.u1_bar_j1_o1y = g1y;
% param_bod.u1_bar_j1_j2x = 2690/1000; 
% param_bod.u1_bar_j1_j2y = 6.592554/1000;    
% param_bod.u2_bar_j2_o2x = g2x;
% param_bod.u2_bar_j2_o2y = g2y;
% param_bod.u2_bar_j2_j3x = 0.45;         
% param_bod.u2_bar_j2_j3y = 0;
% param_bod.u3_bar_j3_o3x = g3x;          
% param_bod.u3_bar_j3_o3y = g3y;
% param_bod.u1_bar_j1_j4x = 2880.080943/1000;
% param_bod.u1_bar_j1_j4y = 0e-3;
% param_bod.u4_bar_j4_o4x = gcx;
% param_bod.u4_bar_j4_o4y = gcy;
% %  
% 
% joints(1).type = 'revolute';
% joints(1).ibody = 3;
% joints(1).jbody = 4;
% joints(1).bar_ibody = [L3-g3x; -g3y];%[bodies(joints(1).ibody).L1/2; 0];
% joints(1).bar_jbody = [-gcx-Lcx;-gcy-Lcy];%[-0.9749; -0.0269];
%                         
% pos.bar_hy1_up_1 = [0.3025-g1x; -0.105 - g1y+0.07];
% pos.bar_hy1_up_0 = [0.26 -1.054186751000000+0.0705]';
% 
% pos.R0 = [0.2697;-1.6067];
% 
% pos.bar_hy2_up_1 = [1.263-g1x; 0.206702194 - g1y];%[-0.1673 0.1858]';
% % pos.bar_hy2_up_2 = [457.227402/1000-0.257068 42.5/1000-0.004]';
% pos.bar_hy2_up_2 = [460.227402/1000-g2x -2.0/1000-g2y]';
% pos.bar_weig_4 = [1970.2/1000-0.754827; % add mass
% 10.565/1000+0.003897];


