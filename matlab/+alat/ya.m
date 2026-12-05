function b = ya(teks)
% YA  Pertanyaan y/t di Command Window.
b = strcmpi(strtrim(input(sprintf('%s (y/t): ', teks), 's')), 'y');
end
