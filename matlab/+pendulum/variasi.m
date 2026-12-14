function [V, nama] = variasi(P)
% Perubahan satu per satu di sekitar nilai ukur (pilihan desain, bukan hasil ukur).
% Peta motor (pendulum.peta_motor) diubah pada kedua arah:
%   K   : kecepatan tunak V dikali k
%   uc  : deadzone digeser, semua titik duty ditambah (k-1)*d0 (d0 = titik nol peta)
%   tau : konstanta waktu T dikali k
ubah = {{'omega', 0.97}, {'omega', 1.03}, {'K', 0.9}, {'K', 1.1}, ...
    {'uc', 0.9}, {'uc', 1.1}, {'b_theta', 2}, {'tau', 1.3}, ...
    {'M_cart', 1.15}};   % M_cart: inersia rotor/pulley (Jm/r^2) yang tidak teridentifikasi
V = cell(size(ubah));
for i = 1:numel(ubah)
    Q = P; n = ubah{i}{1}; k = ubah{i}{2};
    for a = {'plus', 'minus'}
        switch n
            case 'K',   Q.(['motor_v_' a{1}]) = k*Q.(['motor_v_' a{1}]);
            case 'uc',  d = Q.(['motor_duty_' a{1}]); Q.(['motor_duty_' a{1}]) = d + (k - 1)*d(1);
            case 'tau', Q.(['motor_tau_' a{1}]) = k*Q.(['motor_tau_' a{1}]);
        end
    end
    if ~any(strcmp(n, {'K', 'uc', 'tau'}))
        Q.(n) = Q.(n)*k;
    end
    V{i} = Q;
end
nama = cellfun(@(u) sprintf('%s x%g', u{1}, u{2}), ubah, 'UniformOutput', false);
end
