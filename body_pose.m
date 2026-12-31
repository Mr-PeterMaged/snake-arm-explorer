function [q,J,dev] = body_pose(path,s,p)
%BODY_POSE  Joint values that lay the body on the path of the head when the head has gone s metres along it. q = [push; bend y, bend z of joint 1; ...].
% Behind the port the body lies on a straight rail. J: joint positions, dev: largest distance between a link and the curve.
persistent key C S, if isempty(key)||~isequal(key,path), key = path; C = [path(1,1)-3 0 0;path(1,1:3)]; for i = 2:size(path,1), a = path(i-1,4:6); b = path(i,4:6); w = acos(max(-1,min(1,a*b'))); for f = 0.1:0.1:1, if w<1e-6, y = path(i-1,1:3)+f*(path(i,1:3)-path(i-1,1:3)); else, c = b-a*cos(w); c = c/norm(c); r = p.step/w; y = path(i-1,1:3)+r*(sin(f*w)*a+(1-cos(f*w))*c); end, C(end+1,:) = y; end, end, S = [0;cumsum(sqrt(sum(diff(C).^2,2)))]; end %#ok<AGROW>
at = @(u) interp1(S,C,min(S(end),max(0,u))); u = 3+s; J = zeros(p.n+1,3); J(end,:) = at(u); for k = p.n:-1:1, a = u-p.L*1.2; b = u-p.L*0.9; for it = 1:40, m = (a+b)/2; if norm(at(m)-J(k+1,:))>p.L, a = m; else, b = m; end, end, u = (a+b)/2; J(k,:) = at(u); end
q = zeros(2*p.n+1,1); q(1) = J(1,1)-p.base(1); R = eye(3); for k = 1:p.n, d = R'*(J(k+1,:)-J(k,:))'/p.L; z = asin(max(-1,min(1,d(2)))); y = atan2(-d(3),d(1)); q(2*k:2*k+1) = [y;z]; R = R*[cos(y) 0 sin(y);0 1 0;-sin(y) 0 cos(y)]*[cos(z) -sin(z) 0;sin(z) cos(z) 0;0 0 1]; end
if nargout>2, G = at((2.5:0.002:3+s)'); dev = 0; for k = 1:p.n, m = J(k,:)*0.5+J(k+1,:)*0.5; if m(1)>path(1,1), dev = max(dev,min(sqrt(sum((G-m).^2,2)))); end, end, end
end
