function I = cellidx(W,X,Y,Z)
%CELLIDX  Index of the grid cell at a point, 0 outside the grid.
i = floor((X-W.o(1))/W.c)+1; j = floor((Y-W.o(2))/W.c)+1; k = floor((Z-W.o(3))/W.c)+1; ok = i>=1&j>=1&k>=1&i<=W.n(1)&j<=W.n(2)&k<=W.n(3); I = zeros(size(X)); I(ok) = i(ok)+(j(ok)-1)*W.n(1)+(k(ok)-1)*W.n(1)*W.n(2);
end
