function Fs = surrogate_force(w, s, dots, U, s0)

    w_1  = w(1:2);
    w_0  = w(3);
    w_2 = w(4:5);
    w_3 = w(6:7);
    
    Fs = sum(w_1 .* U  + w_2 .* s0 + w_2 .* (s) + w_3 .* dots+w_0);
end