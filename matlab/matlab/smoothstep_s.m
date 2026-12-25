function y = smoothstep_s(s)
% SMOOTHSTEP_S  0 for s<=0, 1 for s>=1, smooth S-curve in between (zero slope at both ends).
s = min(max(s, 0), 1);
y = s .* s .* (3 - 2 * s);
end
