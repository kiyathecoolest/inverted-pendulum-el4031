function r = relatif(f)
% RELATIF  Path relatif terhadap folder utama repo, untuk pesan.
a = alat.akar();
if startsWith(f, a), r = f(numel(a)+2:end); else, r = f; end
end
