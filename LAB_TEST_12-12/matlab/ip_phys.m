function T = ip_phys(varargin)
% IP_PHYS  Isi Table 1 (parameter fisik cart-pendulum) dari hasil identifikasi + ukuran fisik
%
%   ip_phys                       semua ukuran fisik pakai estimasi (lihat default di bawah)
%   ip_phys(M, m, r, Rm)          M, m [kg] timbangan; r [m] jari-jari pulley; Rm [ohm] multimeter
%   ip_phys(M, m, r, Rm, Lrod)    + Lrod [m] panjang batang
%   ip_phys(phys, P, quiet)       phys = struct (dipakai ip_master, lihat cfg.phys di sana)
%   Nilai NaN = belum diukur -> dipakai estimasi dan ditandai "estimasi" di tabel.
%   Hasil: tabel dicetak + disimpan di ip_table1.csv
%
% Hubungan model terukur <-> parameter fisik (induktansi motor diabaikan, Km = Kb dalam SI):
%   cart : Meq x'' = (Km/(Rm r)) u - (b + Bm/r^2 + Km*Kb/(Rm r^2)) x',  Meq = M + m + Im/r^2
%          -> B = Km/(Rm r Meq),   C = (b + Bm/r^2 + Km Kb/(Rm r^2)) / Meq
%   batang: J th'' = m g l sin th - m l x'' cos th - c th',  J = I + m l^2 (terhadap poros)
%          -> w0^2 = m g l / J,   L_eq = J/(m l) = g / w0^2

ph = default_phys(); P = []; quiet = false;
if nargin >= 1 && isstruct(varargin{1})
  f = fieldnames(varargin{1});
  for i = 1:numel(f), ph.(f{i}) = varargin{1}.(f{i}); end
  if nargin >= 2, P = varargin{2}; end
  if nargin >= 3, quiet = varargin{3}; end
else
  names = {'M', 'm', 'r', 'Rm', 'Lrod'};
  for i = 1:min(nargin, 5), if ~isempty(varargin{i}), ph.(names{i}) = varargin{i}; end, end
  if nargin >= 6, P = varargin{6}; end
end
if isempty(P), s = load('ip_params.mat'); P = s.P; end
if ~isfield(P, 'Ts'), P.Ts = 0.005; end
if ~isfield(P, 'g'), P.g = 9.81; end
w0sq = (2*pi/P.T0)^2;
Leq  = P.g / w0sq;

% ---- besaran yang diukur (atau estimasi kalau NaN) ----
[M,  tM]  = pick(ph.M,  ph.estM);
[m,  tm]  = pick(ph.m,  ph.estm);
[r,  tr]  = pick(ph.r,  ph.estr);
if ~isnan(ph.Lrod), l = ph.Lrod/2; tl = 'diukur (L/2)'; else, l = 0.75*Leq; tl = 'dari identifikasi (0,75 L_eq)'; end
Meq = M + m;

% ---- motor: Rm diukur -> Km dari B; kalau belum -> Km dari kecepatan tanpa beban ----
if ~isnan(ph.Rm)
  Rm = ph.Rm; tRm = 'diukur';
  Km = P.B*Rm*r*Meq; tKm = 'turunan (B Rm r Meq)';
else
  Km = ph.Vrated/(ph.rpmNoLoad*2*pi/60); tKm = sprintf('turunan (%g V / %g rpm)', ph.Vrated, ph.rpmNoLoad);
  Rm = Km/(P.B*r*Meq); tRm = 'turunan (Km/(B r Meq))';
end
Kb = Km;
b  = P.C*Meq - Km*Kb/(Rm*r^2);             % gesek viskos gabungan (b + Bm/r^2)
J  = m*l*Leq; I = J - m*l^2;
Fc = Km*P.VF/(Rm*r); Fstall = Km*P.vsupply/(Rm*r);

rows = {
 'Cart mass',                              'M',   M,       'kg',      tM;
 'Pendulum mass',                          'm',   m,       'kg',      tm;
 'Coefficient of friction',                'b',   b,       'N.s/m',   'turunan (C Meq - Km Kb/(Rm r^2))';
 'Pendulum rod inertia',                   'I',   I,       'kg.m^2',  'turunan (m l (L_eq - l))';
 'Pendulum length from pivot to CoM',      'l',   l,       'm',       tl;
 'Acceleration due to gravity',            'g',   P.g,     'm/s^2',   'konstanta';
 'Motor rotor inertia',                    'Im',  ph.Im,   'kg.m^2',  'estimasi (motor DC 25 mm)';
 'Motor viscous friction coefficient',     'Bm',  ph.Bm,   'N.m.s',   'estimasi (motor DC 25 mm)';
 'Motor torque constant',                  'Km',  Km,      'N.m/A',   tKm;
 'Motor back-EMF constant',                'Kb',  Kb,      'V.s/rad', 'turunan (= Km, SI)';
 'Motor armature resistance',              'Rm',  Rm,      'ohm',     tRm;
 'Radius of timing pulley',                'r',   r,       'm',       tr;
 'Sampling period',                        'Ts',  P.Ts,    's',       'dari kode (200 Hz)';
};
T.rows = rows; T.M = M; T.m = m; T.b = b; T.I = I; T.l = l; T.g = P.g; T.Im = ph.Im; T.Bm = ph.Bm;
T.Km = Km; T.Kb = Kb; T.Rm = Rm; T.r = r; T.Ts = P.Ts; T.Leq = Leq; T.Fc = Fc; T.Fstall = Fstall;

if ~quiet
  fprintf('%-36s %-4s %12s  %-8s %s\n', 'Parameter', 'Sim', 'Value', 'Units', 'Jenis');
  for i = 1:size(rows,1)
    fprintf('%-36s %-4s %12.4g  %-8s %s\n', rows{i,1}, rows{i,2}, rows{i,3}, rows{i,4}, rows{i,5});
  end
  fprintf('cek: L_eq = %.4f m, gaya stall = %.1f N, gesek Coulomb = %.1f N\n', Leq, Fstall, Fc);
  if b < 0
    fprintf('!! b negatif: cek r (jari-jari efektif, termasuk gearbox), Rm, atau rpm motor.\n');
  end
end
try
  fid = fopen('ip_table1.csv', 'w');
  fprintf(fid, 'Parameter,Symbol,Value,Units,Jenis\n');
  for i = 1:size(rows,1)
    fprintf(fid, '%s,%s,%.4g,%s,%s\n', rows{i,1}, rows{i,2}, rows{i,3}, rows{i,4}, strrep(rows{i,5}, ',', ';'));
  end
  fclose(fid);
  if ~quiet, fprintf('Table 1 disimpan di ip_table1.csv\n'); end
catch
end
end

function ph = default_phys()
% NaN = belum diukur. Isi dengan hasil ukur supaya baris "estimasi" berubah jadi "diukur".
ph.M = NaN; ph.m = NaN; ph.r = NaN; ph.Rm = NaN; ph.Lrod = NaN;
ph.estM = 0.40;            % kg, estimasi cart + dudukan
ph.estm = 0.10;            % kg, estimasi batang
ph.estr = 0.00637;         % m, pulley GT2 20 gigi (diameter pitch 12,73 mm)
ph.Vrated = 12;            % V, tegangan nominal motor
ph.rpmNoLoad = 5800;       % rpm tanpa beban (label motor)
ph.Im = 1e-6;              % kg m^2, tipikal motor DC 25 mm
ph.Bm = 1e-5;              % N m s, tipikal motor DC 25 mm
end

function [v, tag] = pick(meas, est)
if ~isnan(meas), v = meas; tag = 'diukur'; else, v = est; tag = 'estimasi'; end
end
