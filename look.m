function [V,n,D] = look(W,V,p,T,rng_noise)
%LOOK  Take a depth picture with the tip camera (pose T, looking along its x axis) and update the map V (log-odds; > 0 solid, < 0 free, 0 unknown).
a = linspace(-1,1,p.rays)*tan(p.fov/2); [A,B] = meshgrid(a,a); d = [ones(numel(A),1) A(:) B(:)]; d = d./sqrt(sum(d.^2,2)); d = d(d(:,1)>=cos(p.fov/2)-1e-9,:)*T(1:3,1:3)'; h = W.c/2; s = 0:h:p.range; m = size(d,1); o = T(1:3,4)'; old = nnz(V);
X = o(1)+d(:,1)*s; Y = o(2)+d(:,2)*s; Z = o(3)+d(:,3)*s; I = cellidx(W,X,Y,Z); H = false(size(I)); ok = I>0; H(ok) = W.S(I(ok)); [hit,k] = max(H,[],2); k(~hit) = numel(s)+1; D = (k-1)*h; if nargin>4, j = hit; D(j) = D(j)+p.noise*randn(rng_noise,nnz(j),1); k(j) = max(1,round(D(j)/h)+1); end
r = ceil(p.ring/W.c); [a,b,e] = ndgrid(-r:r); k0 = a.^2+b.^2+e.^2<=(p.ring/W.c)^2; I0 = cellidx(W,o(1)+a(k0)*W.c,o(2)+b(k0)*W.c,o(3)+e(k0)*W.c); I0 = I0(I0>0); w = W.S(I0); V(I0(w)) = min(4,V(I0(w))+1.6); V(I0(~w)) = max(-4,V(I0(~w))-0.6);          % ring of short-range sensors around the head
J = 1:numel(s); free = J<k-1&ok; f = unique(I(free)); V(f) = max(-4,V(f)-0.6); u = find(hit&k<=numel(s)); q = I(sub2ind(size(I),u,k(u))); q = unique(q(q>0)); V(q) = min(4,V(q)+1.6); n = nnz(V)-old;
end
