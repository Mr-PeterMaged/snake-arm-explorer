function M = snake_model(p,scale)
%SNAKE_MODEL  The pushed chain for rbd.c: a slide, then for every link a bend about y and one about z. scale: factor on the masses.
if nargin<2, scale = 1; end, o = struct('rotor',p.rotor,'damping',p.visc,'friction',p.fric,'taumax',p.taumax); M = model_new(0); M.ground(1) = 0; M = model_add(M,'slide',0,'px',p.base,0,[0 0 0],[1 1 1],setfield(setfield(o,'taumax',1e4),'rotor',1)); %#ok<SFLD>
for k = 1:p.n, r = [p.L*(k>1) 0 0]; M = model_add(M,sprintf('y%d',k),2*k-1,'ry',r,0,[0 0 0],[1 1 1],o); m = p.m; c = p.L/2; I = diag([p.Ixx p.Iyy p.Iyy]); if k==p.n, m = p.m+p.mtip; c = (p.m*p.L/2+p.mtip*p.L)/m; j = p.m*(p.L/2-c)^2+p.mtip*(p.L-c)^2; I = I+diag([0 j j]); end, M = model_add(M,sprintf('z%d',k),2*k,'rz',[0 0 0],m*scale,[c 0 0],[1 1 1],setfield(o,'inertia',I*scale)); M.pbody(end+1) = 2*k+1; M.ppos(:,end+1) = [p.L;0;0]; end %#ok<SFLD>
end
