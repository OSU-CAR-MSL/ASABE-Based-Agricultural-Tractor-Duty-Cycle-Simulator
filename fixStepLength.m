function st = fixStepLength(st, n)
% pad a step to n samples (repeat the last sample) if MATLAB rounding made it shorter
names = fieldnames(st);
for j = 1:numel(names)
    v = st.(names{j});
    if numel(v) < n, st.(names{j}) = [v; repmat(v(end), n - numel(v), 1)];
    elseif numel(v) > n, st.(names{j}) = v(1:n); end
end
end
