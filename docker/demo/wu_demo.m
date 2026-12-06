warning('off', 'Octave:shadowed-function');
% Part B: the paper's algorithm (Liao Wu's own code, rvcdlcs/src/thirdparty/dh2poe)
% on several robots: POE -> uniform standard D-H (and regrouped modified D-H),
% verified by forward kinematics on random joint configurations.
root = '/rtb';
addpath([root '/rvcdlcs/src/thirdparty/dh2poe']);
addpath([root '/docker/octave']);   % shim vlog.m first on path
addpath([root '/docker/demo']);
common_fk;                           % helper functions
N   = str2double(getenv('NTRIALS')); if isnan(N), N = 1000; end
sd  = str2double(getenv('SEED'));    if isnan(sd), sd = 1; end
TOL = str2double(getenv('TOL'));     if isnan(TOL), TOL = 1e-9; end
rand('seed', sd); randn('seed', sd); rand('state', sd); randn('state', sd);
format long g

allpass = true;
results = {};
function s = ifelse_(c, a, b)
  if c, s = a; else, s = b; end
end

function [res] = check_model(name, POE, types, N, DHorig)
  % DHorig: struct with fields p, Hb, Ht, ver (optional) for round-trip check
  n = numel(types);
  DHu = POE2DH(POE);
  Hb = DH(DHu(1,:), 'std');
  L  = DHu(2:n+1,:);
  Ht = DH([DHu(n+2,1:2) 0 0], 'std');
  [M, Hbm, Htm] = std2mdf(L, Hb, Ht);
  e = zeros(N, 6);
  for k = 1:N
    q = rand_q(types);
    gP = fkPOE(POE, q);
    gS = fkDH(L, Hb, Ht, q, types, 'std');
    gM = fkDH(M, Hbm, Htm, q, types, 'mdf');
    [e(k,1), e(k,2)] = pose_err(gS, gP);
    [e(k,3), e(k,4)] = pose_err(gM, gP);
    if ~isempty(DHorig)
      gO = fkDH(DHorig.p, DHorig.Hb, DHorig.Ht, q, types, DHorig.ver);
      [e(k,5), e(k,6)] = pose_err(gO, gP);
    end
  end
  res.name = name; res.n = n; res.types = types; res.maxe = max(e, [], 1);
  res.DHu = DHu; res.mdf = M;
  printf('[demo] %-34s n=%d %s | POE vs stdDH: pos %.2e m rot %.2e rad | POE vs mdfDH: pos %.2e rot %.2e', ...
         name, n, types, res.maxe(1:4));
  if ~isempty(DHorig)
    printf(' | POE vs original %sDH: pos %.2e rot %.2e', DHorig.ver, res.maxe(5:6));
  end
  printf('\n');
end

function T = rpyT(r, p)
  T = [rotz(r(3))*roty_(r(2))*rotx(r(1)) p(:); 0 0 0 1];
end
function R = roty_(t)
  R = [cos(t) 0 sin(t); 0 1 0; -sin(t) 0 cos(t)];
end

%% 0) the authors' example.m, verbatim (PUMA 560, std DH -> POE -> DH, q = ones)
disp('==================== authors'' example.m (thirdparty/dh2poe) ====================');
% source() instead of cd+run: the cwd would shadow the vlog shim with upstream vlog.m
source([root '/rvcdlcs/src/thirdparty/dh2poe/example.m']);   % example.m calls clear/close all/clc
root = '/rtb'; N = str2double(getenv('NTRIALS')); if isnan(N), N = 1000; end
TOL = str2double(getenv('TOL')); if isnan(TOL), TOL = 1e-9; end
allpass = true; results = {};
addpath([root '/docker/demo']); common_fk;
[ex1, ex2] = pose_err(fkDH_puma_std, fkPOE_puma);
[ex3, ex4] = pose_err(fkDH_puma_uni, fkPOE_puma);
printf('[demo] example.m (q=ones): |fkDH_std - fkPOE| pos %.2e rot %.2e ; |fkDH_uni - fkPOE| pos %.2e rot %.2e\n', ex1, ex2, ex3, ex4);
allpass = allpass && max([ex1 ex2 ex3 ex4]) < TOL;
rand('seed', 1); rand('state', 1);

disp('==================== robots: random-configuration FK agreement ====================');
I4 = eye(4);
% --- PUMA 560, standard DH (Corke, mdl_puma560), [theta d alpha a]
puma = [0 0 pi/2 0; 0 0 0 0.4318; 0 0.15005 -pi/2 0.0203; 0 0.4318 pi/2 0; 0 0 -pi/2 0; 0 0 0 0];
P = DH2POE(puma, I4, I4, 'RRRRRR', 'std');
results{end+1} = check_model('PUMA560 std-DH (base/tool = I)', P, 'RRRRRR', N, struct('p',puma,'Hb',I4,'Ht',I4,'ver','std'));
% --- PUMA 560 with arbitrary base and tool frames
Hb0 = rpyT([0.1 -0.2 0.7], [0.3 -0.1 0.6]); Ht0 = rpyT([0.4 0.3 -1.1], [0.01 0.02 0.11]);
P = DH2POE(puma, Hb0, Ht0, 'RRRRRR', 'std');
results{end+1} = check_model('PUMA560 std-DH, arbitrary base/tool', P, 'RRRRRR', N, struct('p',puma,'Hb',Hb0,'Ht',Ht0,'ver','std'));
% --- PUMA 560, modified DH (the commented variant in example.m), [alpha a theta d]
pumam = [0 0 0 0; pi/2 0 0 0; 0 0.4318 0 0.15; -pi/2 0.0203 0 0.4318; pi/2 0 0 0; -pi/2 0 0 0];
P = DH2POE(pumam, I4, I4, 'RRRRRR', 'mdf');
results{end+1} = check_model('PUMA560 mdf-DH (example.m variant)', P, 'RRRRRR', N, struct('p',pumam,'Hb',I4,'Ht',I4,'ver','mdf'));
% --- Stanford arm (Corke, mdl_stanford), joint 3 prismatic
stan = [0 0.412 -pi/2 0; 0 0.154 pi/2 0; 0 0 0 0; 0 0 -pi/2 0; 0 0 pi/2 0; 0 0.263 0 0]; % joint 3: d = q3
P = DH2POE(stan, I4, I4, 'RRPRRR', 'std');
results{end+1} = check_model('Stanford arm std-DH (RRPRRR)', P, 'RRPRRR', N, struct('p',stan,'Hb',I4,'Ht',I4,'ver','std'));
% --- UR5 standard DH (Universal Robots)
ur5 = [0 0.089159 pi/2 0; 0 0 0 -0.425; 0 0 0 -0.39225; 0 0.10915 pi/2 0; 0 0.09465 -pi/2 0; 0 0.0823 0 0];
P = DH2POE(ur5, I4, I4, 'RRRRRR', 'std');
results{end+1} = check_model('UR5 std-DH', P, 'RRRRRR', N, struct('p',ur5,'Hb',I4,'Ht',I4,'ver','std'));
% --- UR5 given directly as a POE model (Lynch & Park, Modern Robotics, Ex. 4.5), [w; v]
W1=0.109; W2=0.082; L1=0.425; L2=0.392; H1=0.089; H2=0.095;
S = [0 0 1 0 0 0; 0 1 0 -H1 0 0; 0 1 0 -H1 0 L1; 0 1 0 -H1 0 L1+L2; 0 0 -1 -W1 L1+L2 0; 0 1 0 H2-H1 0 L1+L2]';
Mh = [-1 0 0 L1+L2; 0 0 1 W1+W2; 0 1 0 H1-H2; 0 0 0 1];
P = [S vlog(Mh)];
results{end+1} = check_model('UR5 POE (Modern Robotics, space)', P, 'RRRRRR', N, []);
urMR = results{end};
% --- random chains given directly as POE models (arbitrary axes, R and P joints)
nrand = 20; worst = zeros(1,6); types = 'RRPRRPR';
for t = 1:nrand
  n = numel(types); P = zeros(6, n+1);
  for i = 1:n
    w = randn(3,1); w = w/norm(w); p = randn(3,1)*0.5;
    if types(i) == 'R', P(:,i) = [w; -cross(w,p)]; else, P(:,i) = [0;0;0; w]; end
  end
  g0 = rpyT((2*rand(1,3)-1)*pi, randn(3,1)); P(:,n+1) = vlog(g0);
  r = check_model(sprintf('random 7-DOF RRPRRPR chain #%02d', t), P, types, max(50, round(N/10)), []);
  worst = max(worst, r.maxe);
end
r.name = sprintf('random 7-DOF chains (worst of %d)', nrand); r.maxe = worst; results{end+1} = r;
% --- special geometry: parallel / coincident consecutive axes and a pure-z base axis
P = [0 0 1 0 0 0; 0 0 1 0 -0.3 0; 0 0 1 0 -0.6 0; 0 0 0 0 0 1; 1 0 0 0 0.2 0; 0 0 1 0 0 0]';
P(:,end+1) = vlog(rpyT([pi 0 0.3],[0.7 0 -0.1]));
results{end+1} = check_model('SCARA-like (parallel axes, RRRPRR)', P, 'RRRPRR', N, []);

disp('==================== converted uniform D-H tables ====================');
disp('PUMA560 (identity base/tool): rows = [theta d alpha a]; row1 = base, rows 2..7 = links, row 8 = [theta2 d2] tool');
disp(results{1}.DHu);
disp('UR5 from the Modern-Robotics POE model, uniform std D-H:');
disp(urMR.DHu);
disp('UR5 from the Modern-Robotics POE model, regrouped modified D-H rows [alpha a theta d]:');
disp(urMR.mdf);

disp('==================== summary (max over random configurations) ====================');
for i = 1:numel(results)
  m = results{i}.maxe;
  ok = max(m) < TOL;
  allpass = allpass && ok;
  printf('[demo] %-40s stdDH pos %.1e rot %.1e | mdfDH pos %.1e rot %.1e | origDH pos %.1e rot %.1e  %s\n', ...
         results{i}.name, m, ifelse_(ok, 'OK', 'FAIL'));
end
fid = fopen('/tmp/wu_demo_status', 'w'); fprintf(fid, '%d\n', allpass); fclose(fid);
printf('[demo] Part B (paper algorithm, Wu''s code): %s (tol %.0e)\n', ifelse_(allpass,'PASS','FAIL'), TOL);
