function n31_list()
%N31_LIST  Second set of development segments of the circle: one more segment per day, none of which is in s40.txt.
%
%  From circle_main with at most four segments per day (134 segments, 42 days, checked by its hash): for the j-th of the days that
%  still have a segment, the one whose start time of day is nearest to (j - 0.5) / n * 24 h; ties by height, then by file name. This is
%  the rule of S40 (core/p2_segset.m). It uses no wind value and no result. Copies the 134 files to seg134 and prints the list.
C = p2_segset('circle_main', 'CapPerDay', 4, 'Quiet', true);
assert(strncmp(C.sha256, 'a227e9d87a2ac436', 16), 'n31_list: not the registered set of the circle.');
o = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', 's40.txt')), sprintf('\r'), '')), sprintf('\n'))';
assert(numel(o) == 40 && all(ismember(o, C.files)), 'n31_list: s40.');
r = find(~ismember(C.files(:), o));  day = unique(C.day(r));  n = numel(day);
fprintf('N31 set | %d segments of %d days, %d not in s40, on %d days\n', C.n_seg, C.n_days, numel(r), n);
for j = 1:n
    k = r(strcmp(C.day(r), day{j}));  d = zeros(numel(k), 1);  h = d;  tod = d;
    for i = 1:numel(k)
        M = load(C.files{k(i)}, 'real_t0', 'real_offset_s', 'real_height_m');
        t0 = strtrim(char(M.real_t0));  x = sscanf(t0(12:19), '%d:%d:%d');
        tod(i) = mod(3600 * x(1) + 60 * x(2) + x(3) + double(M.real_offset_s), 86400);
        h(i) = double(M.real_height_m);
        d(i) = abs(tod(i) - (j - 0.5) / n * 86400);  d(i) = min(d(i), 86400 - d(i));
    end
    [~, ~, f] = unique(C.files(k));  [~, q] = sortrows([d, h, f(:)]);  q = q(1);
    fprintf('N31 list | %s | %s | U %.2f | %.2f h\n', C.files{k(q)}, day{j}, C.U(k(q)), tod(q) / 3600);
end
if ~exist('seg134', 'dir'), mkdir('seg134'); end
for i = 1:C.n_seg, copyfile(which(C.files{i}), 'seg134'); end
end
