classdef Kotak < handle
% KOTAK  Wadah nilai yang bisa dibaca onCleanup (data tetap tersimpan saat Ctrl+C).
    properties
        isi = {}
        selesai = false
    end
end
