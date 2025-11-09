function day = initDay()
%INITDAY Initialize struct holding full-day signals.

day.t       = [];   % [s]
day.v       = [];   % [m/s]
day.mode    = [];   % 1=idle,2=transport,3=field

day.F_w     = [];
day.MR      = [];
day.D       = [];
day.Theta   = [];
day.s       = [];
day.TE      = [];
day.B_n     = [];
day.F_soil  = [];
day.T_cm    = [];

day.P_w     = [];
day.P_mr    = [];
day.P_db    = [];
day.P_ax    = [];
day.P_PTO   = [];
day.P_eng   = [];
end
