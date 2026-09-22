function p = params()

% Masses
p.mf = 1.0;          % frame mass [kg]
p.mb = 0.2;          % pendulum mass [kg]
p.m  = p.mf + p.mb;

% Geometry
p.l = 0.5;           % pendulum length [m]

% Inertia
p.I = 0.02;          % frame inertia [kg m^2]

% Gravity
p.g = 9.81;

% Desired swing angle
p.beta_des = deg2rad(75);
p.y_des=1;

% Energy shaping gains
p.k_theta = 2.5;     % torque-based energy gain
p.kp_F     = 1.2;     % thrust-based energy gain
p.kd_F    = 1;

% Attitude stabilization gains (inner loop)
p.kp_theta = 30;
p.kd_theta = 6;

end
