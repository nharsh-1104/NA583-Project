function [phi, phi_simple] = lag_phase_compensation(nom, es)
%LAG_PHASE_COMPENSATION  Demodulation phase phi from the ASSUMED lags.
%
%   Linearised path from dither (lambda0) to the HPF output at s = j*w:
%     inner loop   G(s) = c e^{-s Td} / (s (1 + tau_a s)),  H(s) = 1/(1 + tau_s s)
%                  T(s) = G / (1 + G H)               (lambda / lambda0)
%     mu sensor    M(s) = 1/(1 + tau_m s)
%     HPF          s/(s + wh)
%   phi = -angle(T M HPF), wrapped to [0, 2pi) (demodulation is 2pi-periodic).
%
%   phi_simple is the sum-of-arctangents formula used in run_pesc_phaselag.m
%   (treats inner loop and actuator as cascaded first-order lags), returned
%   for comparison.

s   = 1j*es.w;
G   = nom.c * exp(-s*nom.Td) / (s*(1 + nom.tau_a*s));
H   = 1/(1 + nom.tau_s*s);
T   = G/(1 + G*H);
M   = 1/(1 + nom.tau_m*s);
HPF = s/(s + es.wh);
phi = mod(-angle(T*M*HPF), 2*pi);

phi_simple = atan(es.w/nom.c) + atan(es.w*nom.tau_a) + atan(es.w*nom.tau_m) ...
           + es.w*nom.Td + atan(es.w*nom.tau_s) - atan(es.wh/es.w);
end
