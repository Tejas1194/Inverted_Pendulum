function [F, tau] = control_law(X, p)

% States
theta  = X(3);
beta   = X(4);
dtheta = X(7);
dbeta  = X(8);
y      = X(2);
dy     = X(6);

% Pendulum energy
E = 0.5*p.mb*p.l^2*dbeta^2 ...
    + p.mb*p.g*p.l*(1 - cos(beta));

Ed = p.mb*p.g*p.l*(1 - cos(p.beta_des));
eE = Ed - E;
ey = p.y_des-y;

%% ----------------------------------
% Energy-shaping attitude acceleration
%% ----------------------------------

ddtheta_cmd = -p.k_theta * eE * dbeta;

%% ----------------------------------
% Convert to torque
%% ----------------------------------

tau = p.I * ddtheta_cmd ...
      + p.kp_theta*(0 - theta) ...
      - p.kd_theta*dtheta;

%% ----------------------------------
% Thrust modulation (nonlinear, exact)
%% ----------------------------------

F = (p.m*p.g + p.kp_F*ey -p.kd_F*dy)/cos(theta);

end
