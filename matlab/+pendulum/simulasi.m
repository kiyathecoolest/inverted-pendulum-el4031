function r = simulasi(P, G, D, S, jenis, opsi)
% SIMULASI  Simulasi nonlinear satu percobaan dengan emulasi firmware ESP32.
%   r = pendulum.simulasi(P, G, D, S, jenis, opsi)
%
% P = parameter yang dipakai pengendali, G = "alat" yang disimulasikan
% D = hasil pendulum.rancang, S = parameter swing-up, jenis = 1 (C1) atau 2 (C2)
% opsi (semua opsional):
%   mulai   'gantung' (swing-up) atau 'tegak' (balancing); bawaan 'tegak'
%   z0      kondisi awal [x v phi dphi] untuk 'tegak'
%   xh0     estimasi awal observer; bawaan = pengukuran awal
%   dorong, t_dorong   lonjakan dphi (rad/s) pada waktu t_dorong
%   lama    durasi (s)
%   noise   gangguan pembacaan acak, +/- count (bilangan bulat)
%   kendali false = motor mati, tanpa pengaman (uji open-loop)
%   rekam   true = isi r.log
%
% r.log: t x v theta dtheta u | x_ukur phi_ukur vf wf | xh(1..4) | um
% Nilai di setiap baris berlaku pada waktu t yang sama. xh = estimasi untuk waktu t.
bawaan = struct('mulai', 'tegak', 'z0', zeros(4, 1), 'xh0', [], 'dorong', 0, 't_dorong', 0.5, ...
    'lama', [], 'noise', 0, 'kendali', true, 'rekam', false);
if nargin < 6, opsi = struct(); end
for n = fieldnames(opsi)'
    if ~isfield(bawaan, n{1}), error('Opsi simulasi tidak dikenal: %s', n{1}); end
    bawaan.(n{1}) = opsi.(n{1});
end
opsi = bawaan;

T = D.Ts; nsub = 10; h = T/nsub;
Fg = pendulum.fisik(G);                  % parameter fisik "alat" yang disimulasikan (model dua arah)
gantung = strcmp(opsi.mulai, 'gantung');
if isempty(opsi.lama)
    if gantung, opsi.lama = 25; else, opsi.lama = 5; end
end
N = round(opsi.lama/T);
kDorong = round(opsi.t_dorong/T) + 1;
acak = RandStream('mt19937ar', 'Seed', 4031);   % hasil noise selalu bisa diulang

% state alat: [x-xref, v, theta, dtheta]
if gantung
    z = zeros(4, 1);
else
    z = opsi.z0(:);
    z(3) = z(3) + pi;
end
bal = ~gantung;
t_tangkap = 0;
if gantung, t_tangkap = NaN; end
xl = kuant(z(1), P.m_per_count); tl = kuant(z(3), P.rad_per_count);
vf = z(2); wf = z(4);
xh = [xl; vf; pendulum.wrap(tl - pi); wf];
if ~isempty(opsi.xh0), xh = opsi.xh0(:); end
x_maks = 0; jml = [0 0 0]; gagal = 0;
x1 = xl; x2 = xl;                        % dua sampel sebelumnya untuk pengaman (20 ms)
r = struct('berhasil', false, 'alasan', 'WAKTU_HABIS', 't_tangkap', NaN, 'x_maks', 0, ...
    'phi_rms', NaN, 'u_rms', NaN, 'log', []);
L = zeros(N*opsi.rekam, 15);

for k = 1:N
    t = (k-1)*T;
    if k == kDorong, z(4) = z(4) + opsi.dorong; end

    % --- Pengukuran: encoder terkuantisasi + kecepatan terfilter ---
    xm = kuant(z(1), P.m_per_count);
    tm = kuant(z(3), P.rad_per_count);
    if opsi.noise > 0
        e = randi(acak, [-1 1]*opsi.noise, 2, 1);
        xm = xm + e(1)*P.m_per_count;
        tm = tm + e(2)*P.rad_per_count;
    end
    vf = D.alpha*(xm - xl)/T + (1 - D.alpha)*vf;
    wf = D.alpha*(tm - tl)/T + (1 - D.alpha)*wf;
    xl = xm; tl = tm;
    phi = pendulum.wrap(tm - pi);

    if ~opsi.kendali                         % open-loop: motor mati
        if opsi.rekam, L(k, :) = [t, z', 0, xm, phi, vf, wf, xh', 0]; end
        for j = 1:nsub, z = langkah(z, 0, G, Fg, h); end
        continue
    end

    % --- Pengaman yang sama dengan firmware ---
    maju = (xm - x2)/(2*T) * P.tstop_ms*1e-3;
    x2 = x1; x1 = xm;
    if abs(xm) > P.X, r.alasan = 'BATAS_REL'; break; end
    if (maju > 0 && xm + maju >= P.X) || (maju < 0 && xm + maju <= -P.X)
        r.alasan = 'BATAS_PREDIKSI'; break
    end
    if ~bal && wf^2/(2*P.omega^2) - cos(tm) - 1 > 1
        r.alasan = 'ENERGI_BERLEBIH'; break
    end

    % --- Pindah mode ---
    if ~bal
        xi = phi + wf/P.omega;
        kap = P.c/(P.omega*(1 + P.omega*P.tau));
        if abs(phi) < S.tangkap && abs(xi - kap*vf) < 0.7*kap*P.v_maks && abs(xm) < 0.9*P.X
            bal = true;
            t_tangkap = t;
            jml = [0 0 0];
            xh = [xm; vf; phi; wf];          % observer diisi sebelum dipakai
        end
    elseif abs(phi) > deg2rad(25)
        if ~gantung, r.alasan = 'JATUH'; break; end
        gagal = gagal + 1;
        if gagal > 3, r.alasan = 'GAGAL_TANGKAP'; break; end
        bal = false;                         % jatuh lagi: kembali ke swing-up
        t_tangkap = NaN;
    end

    % --- Hukum kendali (menghasilkan u_model) ---
    if bal
        if jenis == 1
            um = -D.K*[xm; vf; phi; wf];
            vh = vf;
        else
            um = -D.K*xh;
            vh = xh(2);
        end
    else
        um = pendulum.swingup(P, S, t, xm, vf, tm, wf);
        vh = vf;
    end
    um = max(-P.um_maks, min(P.um_maks, um));

    % --- Kompensasi deadzone -> duty timer; um_eff = input yang benar-benar masuk ke model ---
    [u, um_eff] = kompensasi(um, vh, P);
    if opsi.rekam, L(k, :) = [t, z', u, xm, phi, vf, wf, xh', um]; end
    if bal                                   % dihitung juga untuk C1, tetapi hanya untuk log
        xh = D.Ad*xh + D.Bd*um_eff + D.L*([xm; phi] - D.C*xh);
    end

    % --- Alat nonlinear ---
    for j = 1:nsub
        z = langkah(z, u, G, Fg, h);
    end
    x_maks = max(x_maks, abs(z(1)));
    if bal && t - t_tangkap > 3
        jml = jml + [1, pendulum.wrap(z(3) - pi)^2, u^2];
        if t - t_tangkap > 4 && gantung
            break
        end
    end
end
if opsi.rekam
    r.log = L(1:k, :);
    r.log(all(r.log == 0, 2) & (1:k)' > 1, :) = [];   % baris kosong jika pengaman menghentikan uji
end
r.t_tangkap = t_tangkap;
r.x_maks = x_maks;
if jml(1) > 0 && strcmp(r.alasan, 'WAKTU_HABIS')
    r.phi_rms = sqrt(jml(2)/jml(1));
    r.u_rms = sqrt(jml(3)/jml(1));
    r.berhasil = r.phi_rms < deg2rad(3);
    if r.berhasil, r.alasan = 'BERHASIL'; else, r.alasan = 'OSILASI_BESAR'; end
end
end

function [u, um_eff] = kompensasi(um, v, P)
% uc dibagi dua: bagian gesekan (rho) mengikuti arah GERAK,
% bagian driver (1-rho) mengikuti arah INPUT. Transisinya dibuat halus.
if um >= 0, uc = P.uc_plus; ub = P.ub_plus; else, uc = P.uc_minus; ub = P.ub_minus; end
halus = max(-1, min(1, um/0.03));
arah = max(-1, min(1, (v + 0.2*P.K*um)/0.02));
tambah = uc*(P.rho_gesekan*arah + (1 - P.rho_gesekan)*halus);
if abs(v) < 0.005 && ub > uc            % dari diam perlu dorongan sebesar ub
    tambah = tambah + (ub - uc)*halus;
end
u = pendulum.kuantisasi_duty(um + tambah, P.duty_batas, P.duty_level);
um_eff = u - tambah;
if abs(v) < 0.005 && abs(u) < ub, um_eff = 0; end
end

function z = langkah(z, u, G, F, h)
% Model dua arah (pendulum.fisik): cart dan batang saling memengaruhi.
%   Mp*x'' + ml*cos(th)*th'' = Fm - Ff*sign(v) + ml*sin(th)*th'^2
%   ml*cos(th)*x'' + Jp*th'' = h2,  h2 = -b_th*th' - Tk*tanh(th'/0.02) - b2*th'|th'| - mgl*sin(th)
% th'' dieliminasi: Me*x'' = Fm - Ff*sign(v) + ml*sin(th)*th'^2 - ml*cos(th)*h2/Jp,
% Me = Mp - (ml cos th)^2/Jp. Redaman cart dihitung setengah implisit (h = 1 ms), lalu batang.
% Cart diam dan |u| < ub: gesekan statik menahan cart (x'' = 0), batang berayun di poros diam.
v = z(2);
diam = abs(v) < 1e-3;
if u >= 0, ku = F.ku_plus; beq = F.beq_plus; Fk = F.Fk_plus; udz = F.udz_plus; ub = G.ub_plus;
else, ku = F.ku_minus; beq = F.beq_minus; Fk = F.Fk_minus; udz = F.udz_minus; ub = G.ub_minus; end
st = sin(z(3)); ct = cos(z(3));
h2 = -F.b_th*z(4) - F.Tk*tanh(z(4)/0.02) - F.b2*z(4)*abs(z(4)) - F.mgl*st;
if u == 0                                    % motor dilepas (coast): tanpa redaman back-EMF
    dorong = 0; gesek = F.Fk_lepas; b = F.bx;
else
    dorong = ku*sign(u)*max(abs(u) - udz, 0); gesek = Fk; b = beq;
end
if diam && abs(u) < ub
    vb = 0;
else
    if diam, s = sign(u); else, s = sign(v); end
    Me = F.Mp - (F.ml*ct)^2/F.Jp;
    reaksi = F.ml*st*z(4)^2 - F.ml*ct*h2/F.Jp;   % gaya dari batang ke cart
    vb = (v + h*(dorong - gesek*s + reaksi)/Me)/(1 + h*b/Me);
    if ~diam && vb*v < 0 && abs(u) < ub, vb = 0; end   % gesekan tidak membalik arah gerak
end
a = (vb - v)/h;
z(1) = z(1) + h*(v + vb)/2;
z(2) = vb;
f = @(th, w) (-F.b_th*w - F.Tk*tanh(w/0.02) - F.b2*w*abs(w) - F.mgl*sin(th) - F.ml*cos(th)*a)/F.Jp;
k1 = f(z(3), z(4));
wm = z(4) + h/2*k1;
k2 = f(z(3) + h/2*z(4), wm);
z(3) = z(3) + h*wm;
z(4) = z(4) + h*k2;
end

function y = kuant(x, q)
y = round(x/q)*q;
end
