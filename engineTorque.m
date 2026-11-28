function tq = engineTorque(P_eng_W, rpm, eng)
%ENGINETORQUE  Engine actual torque [% of reference torque] from engine power and engine speed (SAE J1939 SPN 513).
%   torque % = 100 * P_eng / (omega * T_ref) + friction %(rpm)
%   P_eng = brake power the engine delivers; friction %(rpm) = engine nominal friction torque (J1939 SPN 514).
omega = rpm(:) * 2*pi/60;
fric  = interp1(eng.fric_rpm, eng.fric_pct, rpm(:), 'linear', 'extrap');
fric  = min(max(fric, min(eng.fric_pct)), max(eng.fric_pct));
tq    = 100 * P_eng_W(:) ./ (omega * eng.T_ref_Nm) + fric;
tq    = min(max(tq, 0), 100);
end
