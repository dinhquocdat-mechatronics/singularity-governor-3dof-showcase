%DEMO_SINGULARITY  Why a fixed damping factor is not enough near a singularity.
%
%   The tool point of the 3-joint arm is asked to move at 0.1 m/s along a
%   straight line that runs out to 99.9 % of full reach (arm almost fully
%   stretched, sigma_min(J) -> 0). Three standard resolved-rate schemes are
%   compared with the same CLIK loop:
%
%     PINV      : qdot = pinv(J) * v
%     DLS small : damped least squares, lambda = 1e-3
%     DLS large : damped least squares, lambda = 5e-2
%
%   Small damping tracks the path but breaks the joint-speed limit; large
%   damping keeps the joints slow but loses millimetres of accuracy.
%   The method proposed in the paper is NOT included in this repository.
%
%   Run from this folder:  demo_singularity
%   Python twin: ../python/demo_singularity.py (produced the README figure)

clear; clc;
addpath(fullfile(fileparts(mfilename('fullpath')), 'lib'));

P        = arm_params();
QDOT_MAX = 2.0;                      % rad/s, joint-speed limit
SPEED    = 0.10;                     % m/s, requested tool speed
DT       = 1e-3;                     % s
R_END    = 0.999*(P.L1 + P.L2);      % stop 0.1 % short of full reach

names   = {'PINV', 'DLS, \lambda = 10^{-3}', 'DLS, \lambda = 5\cdot10^{-2}'};
lambdas = [NaN, 1e-3, 5e-2];         % NaN -> pseudo-inverse
colors  = [0.75 0.22 0.17; 0.17 0.50 0.72; 0.10 0.60 0.31];

figure('Color', 'w', 'Position', [100 100 1100 320]);
for m = 1:numel(names)
    q  = [0.3; 0.6; -1.2];                       % bent elbow, well inside
    p0 = fk3(q, P);
    sh = [0; 0; P.d1];                           % shoulder position
    u  = (p0 - sh) / norm(p0 - sh);              % radial direction -> edge
    S  = R_END - norm(p0 - sh);                  % path length
    n  = floor((S/SPEED + 0.3)/DT) + 1;          % move, then hold

    t = (0:n-1)'*DT;  qd_inf = zeros(n,1);  err = zeros(n,1);  smin = zeros(n,1);
    for k = 1:n
        J     = jac3(q, P.L1, P.L2);
        s_ref = min(SPEED*t(k), S);
        pd    = p0 + s_ref*u;                    % desired tool point
        ff    = SPEED*u * (SPEED*t(k) < S);      % feed-forward velocity
        v     = ff + 5.0*(pd - fk3(q, P));       % CLIK: feed-forward + P term
        if isnan(lambdas(m))
            qd = pinv(J) * v;
        else
            qd = dls_qdot(J, v, lambdas(m));
        end
        qd_inf(k) = max(abs(qd));
        err(k)    = norm(pd - fk3(q, P));
        sv        = svd(J);
        smin(k)   = sv(end);
        q = q + qd*DT;
    end

    fprintf('%-30s peak |qdot| = %7.2f rad/s   final error = %6.2f mm\n', ...
            strrep(names{m}, '\', ''), max(qd_inf), 1e3*err(end));

    subplot(1,3,1); hold on; plot(t, smin, 'Color', colors(m,:), 'LineWidth', 1.4);
    subplot(1,3,2); hold on; semilogy(t, max(qd_inf, 1e-4), 'Color', colors(m,:), 'LineWidth', 1.4);
    subplot(1,3,3); hold on; semilogy(t, max(1e3*err, 1e-4), 'Color', colors(m,:), 'LineWidth', 1.4);
end

subplot(1,3,1); grid on; box on;
title('(a) \sigma_{min}(J)'); xlabel('time [s]'); ylabel('\sigma_{min} [m]');
subplot(1,3,2); grid on; box on; set(gca, 'YScale', 'log');
yline(QDOT_MAX, 'k--', 'joint-speed limit');
title('(b) peak joint speed'); xlabel('time [s]'); ylabel('rad/s');
subplot(1,3,3); grid on; box on; set(gca, 'YScale', 'log');
title('(c) tool-point tracking error'); xlabel('time [s]'); ylabel('mm');
legend(names, 'Location', 'southeast');
