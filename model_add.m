function M = model_add(M,name,parent,type,r,mass,com,box,o)
%MODEL_ADD  Add a link. type: 'free', 'rx','ry','rz' (turning) or 'px','py','pz' (sliding). r: joint position in the parent link.
% box: size of a solid block with this mass, used for the inertia about the centre of mass. o: optional fields rotor, damping, friction, taumax, qmin, qmax, E, inertia.
d = struct('rotor',0,'damping',0,'friction',0,'taumax',1e6,'qmin',-1e3,'qmax',1e3,'E',eye(3),'inertia',[]); if nargin>8, for f = fieldnames(o)', d.(f{1}) = o.(f{1}); end, end, t = find(strcmp(type,{'free','rx','ry','rz','px','py','pz'}))-1; if ischar(parent), parent = find(strcmp(M.name,parent)); if isempty(parent), parent = 0; end, end
if isempty(d.inertia), b = box.^2; d.inertia = mass/12*diag([b(2)+b(3) b(1)+b(3) b(1)+b(2)]); end, M.name{end+1} = name; M.parent(end+1) = parent; M.type(end+1) = t; M.E = [M.E d.E(:)]; M.r = [M.r r(:)]; M.mass(end+1) = mass; M.com = [M.com com(:)]; M.inertia = [M.inertia d.inertia(:)]; M.shape{end+1} = struct('box',box,'com',com(:)); for f = {'rotor','damping','friction','taumax','qmin','qmax'}, M.(f{1})(end+1) = d.(f{1}); end
end
