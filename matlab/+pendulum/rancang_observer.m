function O = rancang_observer(D, P, opsi)
% RANCANG_OBSERVER  Gain prediction observer Controller 2 (EL4031 W7a, W13).
%   O = pendulum.rancang_observer(D, P)          % metode bawaan: 'pole'
%   O = pendulum.rancang_observer(D, P, struct('metode', 'kalman'))
%
% Observer prediksi (estimasi untuk sampel berikutnya):
%   xh(k+1) = Ad*xh(k) + Bd*u_model(k) + L*(y(k) - C*xh(k)),   y = [x; phi]
% u_model = input SETELAH saturasi dan kompensasi deadzone (um_eff di simulasi
% dan firmware), jadi observer melihat input yang benar-benar masuk ke model.
%
% D harus sudah berisi Ad, Bd, C, K, Ts (dari pendulum.rancang).
% opsi (semua opsional, semuanya PILIHAN DESAIN, bukan hasil ukur):
%   metode  'pole'   : pole observer = pole C1 tercepat x 'kali', dibatasi 'batas' (rad/s)
%           'kalman' : steady-state Kalman (dlqe), noise ukur = kuantisasi encoder
%   kali    pengali kecepatan terhadap pole C1 (bawaan 2; W13: 2-4x)
%   acuan   pole C1 acuan: 'tercepat' (bawaan, |Re s| terbesar) atau 'dominan' (terkecil)
%   batas   kecepatan maksimum pole observer, rad/s (bawaan 60, karena noise kuantisasi)
%   sebar   jarak antarpole agar place() tidak memakai pole kembar (bawaan [1 1.1 1.2 1.3])
%   sigma_u simpangan baku gangguan input untuk Kalman, dalam satuan u_model (bawaan 0.05)
%   noise   gangguan pembacaan tambahan, count (bawaan 0 = hanya kuantisasi)
%
% Hasil: O.L (4x2), O.pole (pole Ad-L*C), O.metode, O.opsi.
bawaan = struct('metode', 'pole', 'kali', 2, 'acuan', 'tercepat', 'batas', 60, 'sebar', [1 1.1 1.2 1.3], ...
    'sigma_u', 0.05, 'noise', 0);
if nargin < 3, opsi = struct(); end
for n = fieldnames(opsi)'
    if ~isfield(bawaan, n{1}), error('Opsi observer tidak dikenal: %s', n{1}); end
    bawaan.(n{1}) = opsi.(n{1});
end
opsi = bawaan;

switch opsi.metode
    case 'pole'
        % Pole C1 di bidang s (ekuivalen), lalu dipercepat.
        s = log(eig(D.Ad - D.Bd*D.K))/D.Ts;
        if strcmp(opsi.acuan, 'dominan'), a = min(abs(real(s))); else, a = max(abs(real(s))); end
        cepat = min(opsi.kali*a, opsi.batas);
        p = exp(-cepat*opsi.sebar*D.Ts);
        % acker hanya untuk satu output; dua output memakai place pada sistem dual.
        L = place(D.Ad', D.C', p)';
    case 'kalman'
        % Noise kuantisasi seragam: varians q^2/12 (+ noise baca tambahan jika ada).
        Rv = diag([P.m_per_count^2, P.rad_per_count^2]).*(1/12 + opsi.noise^2/3);
        % Ketidakpastian input (deadzone, gesekan) masuk lewat Bd.
        M = dlqe(D.Ad, D.Bd, D.C, opsi.sigma_u^2, Rv);
        L = D.Ad*M;              % dlqe memberi gain bentuk "current"; prediksi = Ad*M
    otherwise
        error('Metode observer tidak dikenal: %s', opsi.metode);
end
O.L = L;
if strcmp(opsi.metode, 'pole')
    O.pole = p;                       % pole yang diminta (real), bebas sisa numerik eig
else
    O.pole = eig(D.Ad - L*D.C).';     % Kalman bisa memberi pole kompleks
end
O.metode = opsi.metode;
O.opsi = opsi;
if max(abs(O.pole)) >= 1
    error('Pole observer di luar lingkaran satuan (|z| maks %.4f).', max(abs(O.pole)));
end
end
