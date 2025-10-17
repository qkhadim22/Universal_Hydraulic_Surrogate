function [Q_A, Q_B] = DCV43( U,p_h1, p_h2)  

% U: user control signal
% p_h1: hydraulic pressure on piston side
% p_h2: hydraulic pressure on piston-rod side
% p_P: pump pressure
% p_t: tank pressure


param = Get_parameters_Patu();
 p_t = param.p_t;
 p_P =param.pP;
if U >= 1e-6
     Q_A = param.CvA*(U)*sqrt(abs(p_P-p_h1))*sign(p_P-p_h1);
     Q_B = param.CvA*(U)*sqrt(abs(p_h2-p_t))*sign(p_h2-p_t);

elseif -1e-6 < U && U < 1e-6 % U == 0,
Q_A = 0;
Q_B = 0;

else

    Q_A = param.CvA*(U)*sqrt(abs(p_h1-p_t))*sign(p_h1-p_t);
    Q_B = param.CvA*(U)*sqrt(abs(p_P-p_h2))*sign(p_P-p_h2);
end
