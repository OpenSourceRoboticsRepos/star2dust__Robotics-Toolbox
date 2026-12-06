1;
% Shared helpers for the demo scripts (script file: defines functions).

function [ep, er] = pose_err(A, B)
% position error (m) and rotation angle error (rad) between two 4x4 poses
ep = norm(A(1:3,4) - B(1:3,4));
R = A(1:3,1:3)' * B(1:3,1:3);   % rotation angle via atan2 (no acos precision loss)
er = atan2(norm([R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)])/2, (trace(R)-1)/2);
end

function q = rand_q(types)
q = zeros(numel(types),1);
for k = 1:numel(types)
  if types(k) == 'R'
    q(k) = (2*rand-1)*pi;
  else
    q(k) = (2*rand-1)*0.5;
  end
end
end

function [mdf, Hb, Ht] = std2mdf(stdp, Hb_std, Ht_std)
% Regroup a standard D-H chain (rows [theta d alpha a], Wu's order) into the
% modified D-H form (rows [alpha a theta d]) as in eq. (4) of the paper:
%   prod_i Rz(th_i)Tz(d_i)Tx(a_i)Rx(al_i)  =  prod_i Rx(al_{i-1})Tx(a_{i-1})Rz(th_i)Tz(d_i) * Tx(a_n)Rx(al_n)
n = size(stdp,1);
mdf = zeros(n,4);
prev = [0 0];
for i = 1:n
  mdf(i,:) = [prev(1), prev(2), stdp(i,1), stdp(i,2)];
  prev = [stdp(i,3), stdp(i,4)];
end
Hb = Hb_std;
Ht = DH([0 0 prev(1) prev(2)], 'std') * Ht_std;   % Rz(0)Tz(0)Rx(al_n)Tx(a_n)
end
