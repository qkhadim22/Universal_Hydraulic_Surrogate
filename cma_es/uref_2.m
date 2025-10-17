function u = uref_2(t)

Lifting_Time_Start_1 = 0.5;             % Start of lifting mass, m                            
Lifting_Time_End_1   = 2.5;             % End of lifting mass, m
Lowering_Time_Start_1= 3.0;             % Start of lowering mass, m
Lowering_Time_End_1  = 5;             % End of lowering mass, m
Lowering_Time_Start_2= 5.5;             % Start of lowering mass, m
Lowering_Time_End_2  = 7.5;             % End of lowering mass, m
Lowering_Time_Start_3= 8;             % Start of lowering mass, m
Lowering_Time_End_3  = 9.5;             % End of lowering mass, m

if Lifting_Time_Start_1 <= t && t < Lifting_Time_End_1
              u = -10; 
elseif Lowering_Time_Start_1 <= t && t < Lowering_Time_End_1
              u = 10;
elseif Lowering_Time_Start_2 <= t && t < Lowering_Time_End_2
              u = -10; 
elseif Lowering_Time_Start_3 <= t && t < Lowering_Time_End_3
              u = 10;               
else
              u = 0;
end