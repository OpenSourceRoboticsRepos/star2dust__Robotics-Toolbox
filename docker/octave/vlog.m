function xi = vlog(H)
% vlog  Replication shim (docker/octave): twist coordinates of logm(H), in the
% [w; v] order used by Wu's thirdparty/dh2poe code. The upstream vlog.m calls
% SE3.hatvee, which exists in neither rvctools 10.3.1 nor rvcdlcs.
L = real(logm(H));
w = [L(3,2); L(1,3); L(2,1)];
v = L(1:3,4);
xi = [w; v];
end
