% Cross-check model and discrete LQR in MATLAB (Control System Toolbox).
% Matches model_inverted_pendulum_lab.m in uploaded GitHub snapshot.
clear; clc;
Ts=0.01; Kv=0.03787; tau=0.05; L=0.32; b=0.05; g=9.81;
k=3/(2*L); w2=3*g/(2*L);
A=[0 1 0 0;0 -1/tau 0 0;0 0 0 1;0 k/tau w2 -b];
B=[0;Kv/tau;0;-k*Kv/tau]; C=[1 0 0 0;0 0 1 0];
sysd=c2d(ss(A,B,C,zeros(2,1)),Ts,'zoh');
Q=diag([1/(0.275/2)^2 0 1/deg2rad(5)^2 0]); R=1;
[K,P,poles]=dlqr(sysd.A,sysd.B,Q,R);
Lobs=place(sysd.A',C',exp([-12 -14 -16 -18]*Ts))';
disp('K discrete:');disp(K);disp('closed-loop poles:');disp(poles);
disp('observer poles:');disp(eig(sysd.A-Lobs*C));
% Lobs may differ numerically from SciPy for multi-output pole placement.
% Expected K approx [-6.78545136 -53.44259712 -103.84983736 -15.17684538].
% Ts changes require regeneration of AD, BD, K, OBS in ModelGains.h together.
