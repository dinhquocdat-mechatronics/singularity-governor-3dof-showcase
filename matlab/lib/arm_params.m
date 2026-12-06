function P = arm_params()
%ARM_PARAMS  Geometry and inertia of the 3-joint (R-R-R) arm.
%   Units: m, kg, kg*m^2, m/s^2.

% --- Geometry ---
P.L1 = 0.200;      % upper arm
P.L2 = 0.180;      % forearm (to the camera / tool point)
P.d1 = 0.100;      % shoulder height above the base

% --- Inertia (for dynamics, see M_func / C_func / G_func) ---
P.m1 = 1.0;  P.m2 = 1.0;  P.m_cam = 0.2;
P.Izz0 = 0.1;  P.lc1 = 0.10;  P.lc2 = 0.09;  P.g = 9.81;
end
