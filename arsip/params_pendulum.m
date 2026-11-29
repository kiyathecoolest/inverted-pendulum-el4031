%% PARAMETER INVERTED PENDULUM (untuk modelling.slx)
% Jalankan script ini sebelum simulasi Simulink.
% Nama variabel disamakan dengan blok Fcn di modelling.slx: M, m, b, l, I, g

g     = 9.81;          % percepatan gravitasi [m/s^2]

% --- Terukur di lab ---
L     = 0.32;          % panjang batang [m]
x_trk = 0.275;         % panjang lintasan cart [m]
x_max = x_trk/2;       % batas simpangan dari tengah [m]
v_max = 0.03787;       % kecepatan cart saat input penuh [m/s]
M     = 0.32;          % massa cart [kg]
m     = 0.175;         % massa batang pendulum [kg]

% --- Belum terukur (ISI dengan hasil timbangan) ---
b     = 0.1;           % gesekan cart [N/(m/s)]         (SEMENTARA)

% --- Turunan (batang uniform) ---
l     = L/2;           % jarak poros ke pusat massa [m]
I     = m*L^2/12;      % momen inersia terhadap pusat massa [kg.m^2]
