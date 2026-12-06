function V = variasi(P)
% Perubahan satu per satu di sekitar nilai ukur (pilihan desain, bukan hasil ukur).
ubah = {{'omega', 0.97}, {'omega', 1.03}, {'K', 0.9}, {'K', 1.1}, ...
    {'uc', 0.9}, {'uc', 1.1}, {'b_theta', 2}, {'tau', 1.3}, ...
    {'M_cart', 1.15}};   % M_cart: inersia rotor/pulley (Jm/r^2) yang tidak teridentifikasi
V = cell(size(ubah));
for i = 1:numel(ubah)
    Q = P; n = ubah{i}{1}; k = ubah{i}{2};
    if any(strcmp(n, {'K', 'uc', 'tau'}))
        Q.([n '_plus']) = Q.([n '_plus'])*k;
        Q.([n '_minus']) = Q.([n '_minus'])*k;
    else
        Q.(n) = Q.(n)*k;
    end
    V{i} = Q;
end
% rho (bagian uc dari gesekan) yang belum teridentifikasi: uji kedua ujung selangnya
% (identifikasi.m, jackknife data coast). Nilai diganti, bukan dikali.
if isfield(P, 'rho_teridentifikasi') && ~P.rho_teridentifikasi && all(isfield(P, {'rho_bawah', 'rho_atas'}))
    for r = [P.rho_bawah, P.rho_atas]
        Q = P; Q.rho_gesekan = r;
        V{end+1} = Q; %#ok<AGROW>
    end
end
end
