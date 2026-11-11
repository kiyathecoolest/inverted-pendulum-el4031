%% =====================================================================
%  PEMODELAN & SIMULASI INVERTED PENDULUM (KONDISI REAL LAB)
%  Cart digerakkan motor DC lewat timing belt, pendulum = batang uniform
% ======================================================================
%  Data terukur di lab:
%    - kecepatan cart (maks, saat input penuh) : 3.787 cm/s
%    - panjang lintasan cart                    : 27.5 cm
%    - panjang batang pendulum                  : 32 cm
%
%  Ide model:
%  Motor DC + belt + cart menghasilkan dinamika kecepatan orde-1:
%       m_eq*xdd = alpha*V - beta*xd   ->   xdd = (Kv*u - xd)/tau
%  dengan Kv = kecepatan steady-state saat u = 1 (input penuh) dan
%  tau = konstanta waktu motor-cart. Karena cart "dipaksa" oleh motor,
%  percepatan cart menjadi input bagi pendulum, sehingga MASSA BATANG
%  TIDAK DIPERLUKAN (ikut tercoret pada persamaan pendulum).
%
%  Persamaan pendulum (theta = 0 saat TEGAK ke atas), batang uniform
%  berporos di ujung: I_pivot = m*L^2/3, pusat massa di L/2
%       thdd = (3g/2L)*sin(th) - (3/2L)*xdd*cos(th) - b*thd
%
%  State : x = [posisi cart; kecepatan cart; sudut; kecepatan sudut]
%  Input : u = sinyal kendali ternormalisasi (-1..1  ~ PWM -100%..100%)
% ======================================================================
clear; clc; close all;

%% 1. PARAMETER
g      = 9.81;            % m/s^2
L      = 0.32;            % panjang batang [m]            (TERUKUR)
x_trk  = 0.275;           % panjang lintasan [m]          (TERUKUR)
x_max  = x_trk/2;         % batas simpangan dari tengah [m]
Kv     = 0.03787;         % kecepatan cart saat u=1 [m/s] (TERUKUR)
tau    = 0.05;            % konstanta waktu motor-cart [s] (ASUMSI -> identifikasi dari step response)
b      = 0.05;            % redaman poros pendulum [1/s]   (ASUMSI -> identifikasi dari ayunan bebas)

w2 = 3*g/(2*L);           % omega^2 pendulum
k  = 3/(2*L);             % kopling percepatan cart -> pendulum
fprintf('Frekuensi alami pendulum  w = %.3f rad/s (T = %.3f s)\n', sqrt(w2), 2*pi/sqrt(w2));

%% 2. MODEL LINEAR DI POSISI TEGAK (theta = 0)
A = [0      1        0     0;
     0   -1/tau      0     0;
     0      0        0     1;
     0    k/tau     w2    -b];
B = [0; Kv/tau; 0; -k*Kv/tau];
C = [1 0 0 0;             % encoder posisi cart
     0 0 1 0];            % encoder sudut pendulum
D = [0; 0];
sys_up = ss(A,B,C,D);
sys_up.StateName  = {'x','x_dot','theta','theta_dot'};
sys_up.OutputName = {'x','theta'};

%% 3. MODEL LINEAR DI POSISI MENGGANTUNG (theta = pi, phi = theta - pi)
A_dn = [0      1        0     0;
        0   -1/tau      0     0;
        0      0        0     1;
        0   -k/tau    -w2    -b];
B_dn = [0; Kv/tau; 0; k*Kv/tau];
sys_dn = ss(A_dn,B_dn,C,D);

%% 4. ANALISIS SISTEM
disp('--- Pole open-loop (tegak) ---');        disp(eig(A));
disp('--- Pole open-loop (menggantung) ---');  disp(eig(A_dn));
fprintf('Rank controllability = %d dari 4\n', rank(ctrb(A,B)));
fprintf('Rank observability   = %d dari 4\n', rank(obsv(A,C)));
disp('--- Fungsi alih (tegak) ---'); tf(sys_up)

% Estimasi kasar sudut maksimum yang masih bisa dipulihkan:
% perubahan kecepatan cart paling besar = 2*Kv  ->  lompatan thd = k*2*Kv
th_rec = k*2*Kv/sqrt(w2);
fprintf('Batas teoretis sudut yang bisa dipulihkan ~ %.2f deg (tanpa delay motor)\n', rad2deg(th_rec));

%% 5. DESAIN LQR (Bryson's rule)
Q = diag([1/x_max^2, 0, 1/deg2rad(5)^2, 0]);
R = 1;
K = lqr(A,B,Q,R);
disp('--- Gain LQR K ---'); disp(K);
disp('--- Pole loop tertutup ---'); disp(eig(A-B*K));

%% 6. SIMULASI NONLINEAR (dengan saturasi input)
f = @(t,s) pend_nl(s, -K*s, Kv, tau, w2, k, b);
tspan = [0 10];
th0_list = [0.5 1 1.5 2 3];          % sudut awal [deg]
figure('Name','Simulasi nonlinear + LQR','Position',[100 100 900 650]);
for i = 1:numel(th0_list)
    s0 = [0; 0; deg2rad(th0_list(i)); 0];
    [t,S] = ode45(f, tspan, s0, odeset('MaxStep',1e-3));
    u = min(max(-(K*S.').',-1),1);
    subplot(3,1,1); plot(t, rad2deg(S(:,3))); hold on;
    subplot(3,1,2); plot(t, S(:,1)*100);       hold on;
    subplot(3,1,3); plot(t, u);                hold on;
    fprintf('theta0 = %.1f deg -> |theta|max = %.1f deg, |x|max = %.1f cm\n', ...
        th0_list(i), max(abs(rad2deg(S(:,3)))), max(abs(S(:,1)))*100);
end
subplot(3,1,1); ylabel('\theta [deg]'); ylim([-20 20]); grid on; title('Sudut pendulum');
legend(compose('\\theta_0 = %.1f^\\circ', th0_list), 'Location','best');
subplot(3,1,2); ylabel('x [cm]'); grid on; title('Posisi cart');
yline( x_max*100,'r--','batas lintasan'); yline(-x_max*100,'r--'); ylim([-20 20]);
subplot(3,1,3); ylabel('u'); xlabel('t [s]'); grid on; title('Sinyal kendali (tersaturasi \pm1)');

%% 7. RESPON OPEN-LOOP POSISI MENGGANTUNG (validasi dengan ayunan bebas)
figure('Name','Ayunan bebas (menggantung)');
initial(sys_dn, [0;0;deg2rad(10);0], 10); grid on;
title('Ayunan bebas dari \phi_0 = 10^\circ (bandingkan dengan data encoder)');

%% ---------------------------------------------------------------------
function ds = pend_nl(s, u, Kv, tau, w2, k, b)
% Model nonlinear cart (motor orde-1) + batang uniform
    u   = min(max(u,-1),1);              % saturasi PWM
    xd  = s(2); th = s(3); thd = s(4);
    xdd = (Kv*u - xd)/tau;               % dinamika motor-cart
    thdd = w2*sin(th) - k*xdd*cos(th) - b*thd;
    ds = [xd; xdd; thd; thdd];
end
