function day = buildRecordedDay(sched, cfg, pField, pIdle)
%BUILDRECORDEDDAY  Build a working day from a recorded schedule, the same way main.m builds a day:
% the schedule is cut into IDLE steps (tractor standing >= 7 s) and FIELD steps, joined with appendStep.
% sched.v (m/s, recorded ground speed), sched.down (implement down 0/1), sched.grade (%), sched.rpm_set (rpm)
n = numel(sched.v);
isIdle = movmin(double(sched.v < 0.05), 7) > 0;
seg = [1; find(diff(isIdle) ~= 0) + 1; n + 1];
for i = 1:numel(seg)-1                                        % merge runs shorter than 10 s
    if seg(i+1) - seg(i) < 10, isIdle(seg(i):seg(i+1)-1) = isIdle(max(seg(i)-1, 1)); end
end
seg = [1; find(diff(isIdle) ~= 0) + 1; n + 1];
day = initDay();
for i = 1:numel(seg)-1
    idx = (seg(i):seg(i+1)-1)';
    if isIdle(idx(1))
        p = pIdle; p.min = numel(idx)/60; p.rpm_set = sched.rpm_set(idx(1));
        st = buildIdleStep(day, cfg, p);
        st = fixStepLength(st, numel(idx));
    else
        p = pField;
        p.v_profile = sched.v(idx);
        p.liftMask = sched.down(idx) < 0.5;
        p.grade_profile_pct = sched.grade(idx);
        p.rpm_set = sched.rpm_set(idx);
        st = buildFieldStep(day, cfg, p);
    end
    day = appendStep(day, st);
end
end
