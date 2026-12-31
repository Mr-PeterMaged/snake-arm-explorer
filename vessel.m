function W = vessel(kind)
%VESSEL  The place to inspect, as a grid of 10 mm cubes: a closed tank with two plates inside, each with one hole, and some pipes. true = solid.
if nargin==0, kind = 1; end, c = 0.01; x = -0.10:c:1.10; y = -0.45:c:0.45; z = y; [X,Y,Z] = ndgrid(x,y,z); r = hypot(Y,Z); S = r>0.40|X<0.02|X>1.0; port = hypot(Y,Z)<0.06&X<0.03; S(port) = false; S(X<-0.005&r<0.06) = false;
if kind==1, h = [0.32 0.16 0.10;0.66 -0.17 -0.05]; pipe = [0.50 0 0.02;0.84 0.12 0.03]; else, h = [0.36 -0.10 -0.17;0.70 0.05 0.19]; pipe = [0.20 0.15 0.03;0.53 -0.05 0.03]; end
for i = 1:2, S = S|(abs(X-h(i,1))<0.011&hypot(Y-h(i,2),Z-h(i,3))>0.085); if kind==1, S = S|hypot(X-pipe(i,1),Y-pipe(i,2))<pipe(i,3); else, S = S|hypot(X-pipe(i,1),Z-pipe(i,2))<pipe(i,3); end, end
W = struct('S',S,'c',c,'o',[x(1) y(1) z(1)]-c/2,'n',size(S)); F = S&(convn(double(~S),ones(3,3,3),'same')>0); in = X>0.0&X<1.02&r<0.42; W.skin = F&in;                       % skin: the inner surface that can be inspected
end
