% Run from the project root with octave-cli -qfH tests/reference/generate.m
addpath('tests/reference');
addpath('third_party/scancontext_tro/tro2022/scancontext/desc');
addpath('third_party/scancontext_tro/tro2022/scancontext/alg');
% Each record is x, y, base height, number of vertical returns 0.75 m apart.
columns = [1.25, 0.25, -2, 6; -1.25, 1.25, -4, 5; -3.25, -2.25, 0, 7;
           5.25, -1.25, 0.25, 8; 0, 2.25, 0, 5; -2.25, 0, 0, 6;
           3.25, 1.25, 0, 4; 2.25, -3.25, 0, 5; 1.25, -1.25, 0, 5];
xyz = [];
for row = columns'
    for i = 0:row(4)-1
        xyz(end+1,:) = [row(1), row(2), row(3) + i*.75];
    end
end
cloud = pointCloud(xyz);
views = ptcloud2polarcontextAug(cloud, 8, 4, 4, 7);
assert(isequal(views{1}, ptcloud2polarcontext(cloud, 8, 4, 4)));
views{8} = ptcloud2cartcontext(cloud, [1,1], [4,4]);
views{9} = ptcloud2cartcontext(pointCloud(xyz.*[-1,-1,1]), [1,1], [4,4]);
file = fopen('tests/reference/sc_expected.txt','w');
for i = 1:length(views)
    img = views{i};
    vals = [img(:)', sc2invkey(img), sc2invkeyL0(img), sc2vkey(img)];
    fprintf(file, '%.16g', vals(1)); fprintf(file, ' %.16g', vals(2:end)); fprintf(file, '\n');
end
for i = [2:7,9]
    candidate = views{i};
    if i==9
      query = views{8};
    else
      query = views{1};
    end
    init = alignUsingSectorKey(sc2vkey(query),sc2vkey(candidate));
    [dist, shift] = sc_dist_fast_with_argalign(candidate,query,init,.25);
    [full, idx] = sc_dist_with_argalign(candidate,query);
    fprintf(file, '%.16g %d %.16g %d\n',dist,shift,full,idx);
end
fclose(file);
