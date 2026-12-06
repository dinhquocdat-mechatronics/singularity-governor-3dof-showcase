function qd = dls_qdot(J, v, lambda)
%DLS_QDOT  Damped-least-squares joint velocity: qd = J'(JJ' + lambda^2 I)^-1 v.
qd = J' * ((J*J' + lambda^2*eye(size(J,1))) \ v);
end
