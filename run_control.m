function run_control()
%RUN_CONTROL  Follow the longest path of the exploration with three controllers whose masses are 10 % wrong. About 2 min.
p = snake_params(); S = load('data/study.mat'); fprintf('Vessel  control        head error mean / largest    largest joint torque   smallest gap to the wall\n'); for k = 1:2, W = vessel(k); q = S.run{k,1}.path; [~,i] = max(cellfun(@(x) size(x,1),q)); P = q{i}; L = (size(P,1)-1)*p.step; for m = {'model','pd+gravity','pd'}, r = run_dynamics(W,P,0.1,L,p,m{1}); if r.clear<=0, t = 'touches it'; else, t = sprintf('%.1f mm',1e3*r.clear); end, fprintf('%d       %-12s   %5.1f / %5.1f mm             %4.1f Nm               %s\n',k,m{1},1e3*mean(r.err),1e3*max(r.err),max(r.tau),t); end, end
end
