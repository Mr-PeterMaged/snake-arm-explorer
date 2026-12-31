function r = explore(W,p,how,maxmove)
%EXPLORE  The head looks, the map grows, the next look-out is chosen, the snake pulls back to where its path branches off and pushes on. Nothing is known in advance except the port.
% how: 'gain' = most unknown space seen per distance moved, 'near' = nearest look-out that shows something new, 'straight' = push straight ahead only (a stiff borescope).
if nargin<4, maxmove = 30; end, s = RandStream('mt19937ar','Seed',5); V = zeros(W.n); cur = [-0.02 0 0 1 0 0]; T = frame(cur); V = look(W,V,p,T,s); r = struct('path',{{cur}},'moved',0,'seen',seen(V),'false',0,'goal',zeros(0,3)); moved = 0; hist = 0; tried = zeros(0,6); k = 0;
    function c = seen(M), c = nnz(M>0&W.skin)/nnz(W.skin); end
while moved<maxmove, N = grow_tree(W,V,p,cur); me = size(cur,1); cost = p.step*((me-N.br)+max(0,N.lev+1-N.br)); c = find(N.lev>0); c = c(randperm(s,numel(c),min(numel(c),500))); if strcmp(how,'straight'), c = find(abs(N.pos(:,2))+abs(N.pos(:,3))<1e-6&N.dir(:,1)>1-1e-6); end, if ~isempty(tried), d = min(pdist2([N.pos(c,:) 0.1*N.dir(c,:)],tried),[],2); c = c(d>0.03); end, if isempty(c), break, end
    g = zeros(numel(c),1); for i = 1:numel(c), g(i) = gain(W,V,p,[N.pos(c(i),:) N.dir(c(i),:)]); end, if max(g)<60, break, end, switch how, case 'gain', [~,b] = max(g./(cost(c)+0.15)); case 'near', q = cost(c); q(g<0.15*max(g)) = inf; [~,b] = min(q); otherwise, [~,b] = max(g./(cost(c)+0.15)); end, b = c(b);
    way = b; while way(1)>1, way = [N.par(way(1));way]; end, new = [N.pos(way,:) N.dir(way,:)]; br = N.br(b); for i = me-1:-1:br, cur = cur(1:i,:); moved = moved+p.step; log(); end, for i = br+1:size(new,1), cur = new(1:i,:); moved = moved+p.step; V = look(W,V,p,frame(cur),s); log(); end %#ok<AGROW>
    k = k+1; r.goal(k,:) = cur(end,1:3); if seen(V)-hist<2e-4, tried(end+1,:) = [cur(end,1:3) 0.1*cur(end,4:6)]; end, hist = seen(V); end %#ok<AGROW>
r.V = V; r.final = r.seen(end); r.length = moved; r.wrong = nnz(V>0&~W.S&~near(W.S))/max(1,nnz(V>0));
    function log(), r.path{end+1} = cur; r.moved(end+1) = moved; r.seen(end+1) = seen(V); end
end
function n = near(S), n = convn(double(S),ones(3,3,3),'same')>0; end
function g = gain(W,V,p,q), T = frame(q); a = linspace(-1,1,11)*tan(p.fov/2); [A,B] = meshgrid(a,a); d = [ones(121,1) A(:) B(:)]; d = d./sqrt(sum(d.^2,2)); d = d(d(:,1)>=cos(p.fov/2),:)*T(1:3,1:3)'; s = 0.02:0.02:p.range; I = cellidx(W,q(1)+d(:,1)*s,q(2)+d(:,2)*s,q(3)+d(:,3)*s); M = ones(size(I)); M(I>0) = V(I(I>0)); open = cumsum(M>0,2)==0; g = sum(sum((M==0&open).*s.^2))/0.02; end
