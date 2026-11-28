function P = hydraulicPower(hyd)
%HYDRAULICPOWER  Engine power taken by the implement hydraulic circuits [W].
%   P = sum_i  Q_i * dp_i / eta_pump,   Q_i = flowPct_i/100 * Q_valve_rated   (ISO 11783 aux valve flow setting)
% hyd.flowPct (vector, %), hyd.Q_valve_rated_lpm, hyd.dp_bar (vector or scalar), hyd.eta_pump
Q = hyd.flowPct(:)/100 * hyd.Q_valve_rated_lpm / 60000;          % m^3/s
dp = hyd.dp_bar(:) .* ones(size(Q)) * 1e5;                         % Pa
P = sum(Q .* dp) / hyd.eta_pump;
end
