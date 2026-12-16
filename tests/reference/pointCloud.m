% Octave shim for a fixed fixture containing one point per voxel.
function pc = pointCloud(points)
  pc.Location = points;
  pc.Count = size(points,1);
end
