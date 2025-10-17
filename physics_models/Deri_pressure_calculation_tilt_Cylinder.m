function [p3_dot,p4_dot] = Deri_pressure_calculation_tilt_Cylinder(param, U2,p3,p4,s2,dots2,Va1,Vb1,A1,A2,pP)

[Qd3,Qd4] = Directional_Flowrates_Valve_Tilt(U2,pP,p3,p4);

l1 = s2 - param.H2;
l2 = param.l_cy2 - l1;

Vh1        = Va1+A1*l1;
Vh2        = Vb1+A2*l2;

% Calculate the effective bulk modulus
[Be1,Be2]     = EffectiveBulkModulus_2(param,p3,p4,s2);

% Derivatives of pressures
p3_dot         = (Be1)/(Vh1)*(Qd3-A1*dots2);       % dotp_3
p4_dot         = (Be2)/(Vh2)*(A2*dots2-Qd4);       % dotp_4
