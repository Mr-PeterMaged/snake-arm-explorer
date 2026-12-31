function T = frame(q)
%FRAME  Pose of the head, x axis along the last direction of the path q (rows [pos dir]); no roll about x.
d = q(end,4:6)'; [~,j] = min(abs(d)); e = zeros(3,1); e(j) = 1; y = cross(d,e); y = y/norm(y); T = [d y cross(d,y) q(end,1:3)';0 0 0 1];
end
