function u = kuantisasi_duty(u, batas, level)
% KUANTISASI_DUTY  Duty timer sebenarnya, sama dengan tingkatDuty() di firmware.
% Duty fisik ESP32 = n/level. Driver mengubah n = level-1 menjadi 100%, jadi
% nilai itu dihindari. Hasilnya tidak pernah melebihi batas.
n = min(round(abs(u)*level), floor(batas*level + 1e-3));
if n == level - 1, n = n - 1; end
u = sign(u)*n/level;
end
