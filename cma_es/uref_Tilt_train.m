function u = uref_Tilt(t)

%  Lifting_Time_Start_1 = 0.5;             % Start of lifting mass, m                            
% Lifting_Time_End_1   = 5;             % End of lifting mass, m
% Lowering_Time_Start_1= 5.5;             % Start of lowering mass, m
% Lowering_Time_End_1  = 9.22;             % End of lowering mass, m
% Lifting_Time_Start_2 = 15.5;             % Start of lifting mass, m                            
% Lifting_Time_End_2   = 17.5;             % End of lifting mass, m
% Lowering_Time_Start_2  = 18.;
% Lowering_Time_End_2  = 19.5;

% 
%  Lifting_Time_Start_1 = 0.30;             % Start of lifting mass, m                            
% Lifting_Time_End_1   = 4.80;             % End of lifting mass, m
% Lowering_Time_Start_1= 5.30;             % Start of lowering mass, m
% Lowering_Time_End_1  = 9.635;             % End of lowering mass, m
% Lifting_Time_Start_2 = 15.5;             % Start of lifting mass, m                            
% Lifting_Time_End_2   = 17.5;             % End of lifting mass, m
% Lowering_Time_Start_2  = 18.;
% Lowering_Time_End_2  = 19.5;

 Lifting_Time_Start_1 = 0.25;             % Start of lifting mass, m                            
Lifting_Time_End_1   = 2.40;             % End of lifting mass, m
Lowering_Time_Start_1= 2.70;             % Start of lowering mass, m
Lowering_Time_End_1  = 4.78;             % End of lowering mass, m
Lifting_Time_Start_2 = 15.5;             % Start of lifting mass, m                            
Lifting_Time_End_2   = 17.5;             % End of lifting mass, m
Lowering_Time_Start_2  = 18.;
Lowering_Time_End_2  = 19.5;

Lowering_Time_Start_3  = 8.5;
Lowering_Time_End_3  = 9;

Lowering_Time_Start_4  = 10.5;
Lowering_Time_End_4  = 11;

Lowering_Time_Start_5  = 11.5;
Lowering_Time_End_5  = 13;

Lowering_Time_Start_6  = 13.5;
Lowering_Time_End_6  = 15;

Lowering_Time_Start_7  = 15.5;
Lowering_Time_End_7  = 17;


Lowering_Time_Start_8  = 17.5;
Lowering_Time_End_8  = 19;



if Lifting_Time_Start_1 <= t && t < Lifting_Time_End_1
              u = -10; 
elseif Lowering_Time_Start_1 <= t && t < Lowering_Time_End_1
              u = 10; 

elseif Lifting_Time_Start_2 <= t && t < Lifting_Time_End_2
              u = -10;
elseif Lowering_Time_Start_2 <= t && t < Lowering_Time_End_2
              u = -10; 
% elseif Lowering_Time_Start_3 <= t && t < Lowering_Time_End_3
%               u = 10; 
% 
% elseif  Lowering_Time_Start_4<= t && t < Lowering_Time_End_4
%               u = -10; 
% 
% elseif  Lowering_Time_Start_5<= t && t < Lowering_Time_End_5
%               u = 10; 
% elseif  Lowering_Time_Start_6<= t && t < Lowering_Time_End_6
%               u = -10;
% 
% elseif  Lowering_Time_Start_7<= t && t < Lowering_Time_End_7
%               u = 10;
% 
% elseif  Lowering_Time_Start_8<= t && t < Lowering_Time_End_8
%               u = -10;
else
              u = 0;
end