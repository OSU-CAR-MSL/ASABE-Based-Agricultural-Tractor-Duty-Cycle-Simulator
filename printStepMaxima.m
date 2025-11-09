function printStepMaxima(day)
%PRINTSTEPMAXIMA Compute maxima by operating mode and display a table.
%
% Modes:
%   1 = Idle
%   2 = Transport
%   3 = Field work

modes     = [1 2 3];
modeNames = {'Idle','Transport','Field work'};

EngPower_kW  = zeros(numel(modes),1);
MotionRes_kW = zeros(numel(modes),1);
Drawbar_kW   = zeros(numel(modes),1);
Traction_kW  = zeros(numel(modes),1);
PTO_kW       = zeros(numel(modes),1);
MaxVel_mps   = zeros(numel(modes),1);

for i = 1:numel(modes)
    m = modes(i);
    idx = (day.mode == m);

    EngPower_kW(i)  = max(day.P_eng(idx))/1000;
    MotionRes_kW(i) = max(day.P_mr(idx))/1000;
    Drawbar_kW(i)   = max(day.P_db(idx))/1000;
    Traction_kW(i)  = max(day.P_w(idx))/1000;
    PTO_kW(i)       = max(day.P_PTO(idx))/1000;
    MaxVel_mps(i)   = max(day.v(idx));
end

Mode = categorical(modeNames(:));
T = table(Mode, EngPower_kW, MotionRes_kW, Drawbar_kW, ...
          Traction_kW, PTO_kW, MaxVel_mps);

disp('-------------------------------------------------------------------');
disp('Maximum values by operating mode');
disp(T);
end
