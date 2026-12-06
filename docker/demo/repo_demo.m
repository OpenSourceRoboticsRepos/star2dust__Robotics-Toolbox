warning('off', 'Octave:shadowed-function');
% Part C: the repository's own wrappers rvcdlcs/src/robotics/{dh2poe,poe2dh}.m
% (twists in [v; w] order, built on Corke's rvctools 10.3.1), checked against
% rvctools SerialLink forward kinematics.
root = '/rtb';
rvc = [root '/rvctools/release10.3.1'];
addpath([rvc '/common']); addpath([rvc '/robot']);
addpath([root '/rvcdlcs/src/thirdparty/dh2poe/lib']);
addpath([root '/rvcdlcs/src/common']); addpath([root '/rvcdlcs/src/robotics']);
N   = str2double(getenv('NTRIALS')); if isnan(N), N = 1000; end
TOL = str2double(getenv('TOL'));     if isnan(TOL), TOL = 1e-9; end
rand('state', 2);
ok_all = true;

function [ep, er] = perr(A, B)
  ep = norm(A(1:3,4) - B(1:3,4));
  R = A(1:3,1:3)' * B(1:3,1:3);
  er = atan2(norm([R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)])/2, (trace(R)-1)/2);
end
function g = fkpoe_vw(xi, q)   % [v; w] twists, last column = initial pose
  g = eye(4);
  for i = 1:numel(q), g = g * expm(wedge(xi(:,i)) * q(i)); end
  g = g * expm(wedge(xi(:,end)));
end
function T = toT(x)
  if isnumeric(x), T = x; else, T = x.T; end
end

% robots: Corke dh rows [theta d a alpha] (rvctools order), sigma (0 R, 1 P)
rob = {};
rob{end+1} = struct('name','PUMA560', 'dh',[0 0 0 pi/2; 0 0 0.4318 0; 0 0.15005 0.0203 -pi/2; 0 0.4318 0 pi/2; 0 0 0 -pi/2; 0 0 0 0], 'type','RRRRRR');
rob{end+1} = struct('name','Stanford', 'dh',[0 0.412 0 -pi/2; 0 0.154 0 pi/2; 0 0 0 0; 0 0 0 -pi/2; 0 0 0 pi/2; 0 0.263 0 0], 'type','RRPRRR');
rob{end+1} = struct('name','UR5', 'dh',[0 0.089159 0 pi/2; 0 0 -0.425 0; 0 0 -0.39225 0; 0 0.10915 0 pi/2; 0 0.09465 0 -pi/2; 0 0.0823 0 0], 'type','RRRRRR');

for r = 1:numel(rob)
  R = rob{r}; n = numel(R.type); sig = (R.type == 'P')';
  try
    sl = SerialLink([R.dh sig], 'name', R.name);
    have_sl = true;
  catch err
    have_sl = false; printf('[demo] rvctools SerialLink unavailable in Octave (%s): using stdDH.m product for D-H FK\n', err.message);
  end
  xi = dh2poe(R.dh, R.type);                        % repo DH -> POE
  [dh2, Ht2, sig2] = poe2dh(xi);                    % repo POE -> DH
  sl2 = [];
  if have_sl, sl2 = SerialLink([dh2 (R.type=='P')'], 'tool', Ht2, 'name', [R.name '_conv']); end
  % poe2dh drops the base row (POE2DH_Joint of xi_1); rebuild it to test the rest of the chain
  [tb, db, ab, aa] = POE2DH_Joint([xi(4:6,1); xi(1:3,1)]);
  Hb2 = stdDH([tb db aa ab]);
  printf('[demo]   %s: base row dropped by poe2dh = [theta d a alpha] = [%s]\n', R.name, num2str([tb db aa ab], 6));
  e = zeros(N, 8);
  for k = 1:N
    q = (2*rand(1,n)-1)*pi; q(R.type=='P') = q(R.type=='P')/pi*0.5;
    gP = fkpoe_vw(xi, q);
    if have_sl
      gD = toT(sl.fkine(q));  gC = toT(sl2.fkine(q));
    else
      gD = eye(4); gC = eye(4);
      for i = 1:n
        d = R.dh(i,:);  if R.type(i)=='R', d(1)=d(1)+q(i); else, d(2)=d(2)+q(i); end; gD = gD*stdDH(d);
        d = dh2(i,:);   if R.type(i)=='R', d(1)=d(1)+q(i); else, d(2)=d(2)+q(i); end; gC = gC*stdDH(d);
      end
      gC = gC*Ht2;
    end
    [e(k,1), e(k,2)] = perr(gP, gD);   % dh2poe vs original DH (SerialLink)
    [e(k,3), e(k,4)] = perr(gC, gD);   % poe2dh(dh2poe(DH)) as returned vs original DH
    [e(k,5), e(k,6)] = perr(Hb2*gC, gD); % with the dropped base row re-applied
  end
  m = max(e, [], 1);
  printf('[demo] repo %-9s SerialLink=%d | dh2poe POE vs DH: pos %.1e rot %.1e | poe2dh DH (as returned) vs DH: pos %.1e rot %.1e | Hb*poe2dh DH vs DH: pos %.1e rot %.1e | sigma(poe2dh)=[%s] true=[%s]\n', ...
         R.name, have_sl, m(1:6), num2str(sig2'), num2str(sig'));
  ok = max(m([1 2 5 6])) < TOL;
  if ~isequal(sig2(:), sig(:))
    printf('[demo]   note: poe2dh joint-type flag differs from the true joint types (it tests xi(6)==0, i.e. w_z==0, in the local frame)\n');
  end
  ok_all = ok_all && ok;
end
fid = fopen('/tmp/repo_demo_status', 'w'); fprintf(fid, '%d\n', ok_all); fclose(fid);
if ok_all, s = 'PASS'; else, s = 'FAIL'; end
printf('[demo] Part C (repo rvcdlcs dh2poe/poe2dh, rvctools helpers): %s (dh2poe exact; poe2dh exact up to its dropped base row)\n', s);
