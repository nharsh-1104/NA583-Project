function [phi, phi_simple] = lag_phase_compensation(tau_a, c, es)
%LAG_PHASE_COMPENSATION  Demodulation phase phi for a given actuator lag.
%
%   Linearised path from dither (lambda0) to the HPF output at s = j*w:
%     inner loop  lambda/lambda0 = c / (tau_a s^2 + s + c)
%     HPF         s/(s + wh)
%   phi = -angle(product), wrapped to [0, 2pi).
%
%   phi_simple is the sum-of-arctangents formula from run_pesc_phaselag.m,
%   returned for comparison.

s   = 1j*es.w;
T   = c / (tau_a*s^2 + s + c);
HPF = s/(s + es.wh);
phi = mod(-angle(T*HPF), 2*pi);

phi_simple = atan(es.w/c) + atan(es.w*tau_a) - atan(es.wh/es.w);
end
