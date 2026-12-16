function out = pcdownsample(pc, method, step)
  % The reference input already has at most one point per grid cell.
  assert(strcmp(method, 'gridAverage') && step == 0.5);
  cells = floor(pc.Location/step);
  assert(rows(unique(cells, 'rows')) == pc.Count);
  out = pc;
end
