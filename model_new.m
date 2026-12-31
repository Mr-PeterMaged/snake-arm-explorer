function M = model_new(floating)
%MODEL_NEW  Empty robot for rbd.c. floating = 1: the first link added is free to move.
M = struct('floating',floating,'gravity',9.81,'parent',[],'type',[],'E',[],'r',[],'mass',[],'com',[],'inertia',[],'rotor',[],'damping',[],'friction',[],'taumax',[],'qmin',[],'qmax',[],'pbody',[],'ppos',[],'terrain',[],'ground',[4e4 400 4e4 200 0.8]); M.name = {}; M.shape = {}; M.pbody = zeros(1,0); M.ppos = zeros(3,0);
end
