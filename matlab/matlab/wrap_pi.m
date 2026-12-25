function a = wrap_pi(a)
% WRAP_PI  wrap an angle to [-pi, pi)
a = mod(a + pi, 2 * pi) - pi;
end
