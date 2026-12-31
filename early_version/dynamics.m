function dX = dynamics(t, X, p)

% States
x     = X(1);
y     = X(2);
theta = X(3);
beta  = X(4);

dx     = X(5);
dy     = X(6);
dtheta = X(7);
dbeta  = X(8);

phi  = theta + beta;
dphi = dtheta + dbeta;

% Control inputs
[F, tau] = control_law(X, p);

% Shorthands
m  = p.m;
mb = p.mb;
l  = p.l;
g  = p.g;

%% -------------------------------
% Frame angular acceleration
%% -------------------------------

ddtheta = tau / p.I;

%% -------------------------------
% Solve coupled equations:
% [ddx; ddy; ddbeta]
%% -------------------------------

A = [ ...
    m, 0, mb*l*cos(phi);
    0, m, mb*l*sin(phi);
    cos(phi), sin(phi), l ...
];

b = [ ...
    -F*sin(theta) ...
      + mb*l*sin(phi)*dphi^2 ...
      - mb*l*cos(phi)*ddtheta;

     F*cos(theta) - m*g ...
      - mb*l*cos(phi)*dphi^2 ...
      - mb*l*sin(phi)*ddtheta;

    -g*sin(phi) - l*ddtheta ...
];

sol = A \ b;

ddx    = sol(1);
ddy    = sol(2);
ddbeta = sol(3);

%% -------------------------------
% Assemble state derivatives
%% -------------------------------

dX = zeros(8,1);

dX(1) = dx;
dX(2) = dy;
dX(3) = dtheta;
dX(4) = dbeta;

dX(5) = ddx;
dX(6) = ddy;
dX(7) = ddtheta;
dX(8) = ddbeta;

end
