% =========================================================
%  Inverted Pendulum Simulation — Opposed Thrust PID
%  Two propellers at different distances from pivot axis
%  Random impulses every ~5 seconds
% =========================================================

clear; clc; close all;

%% --- PHYSICAL PARAMETERS ---
m      = 0.08;      % pendulum mass (kg)  ~80g estimate
L      = 0.25;      % distance to CoM from pivot (m)
I      = m * L^2;   % moment of inertia (kg·m²)  point mass approx
g      = 9.81;      % gravity (m/s²)
b      = 0.005;     % damping coefficient (N·m·s/rad)

% Motor geometry
dist_A = 0.30;      % Motor A distance from axis (m) — FAR
dist_B = 0.205;     % Motor B distance from axis (m) — CLOSE

% Max thrust per motor (N) — 8520 coreless ~25g thrust max
F_max  = 0.25;

% Torque ratio (matches Arduino code)
TORQUE_RATIO = dist_B / dist_A;   % ~0.683

%% --- PID GAINS (match Arduino code) ---
Kp = 12.0;
Ki = 0.05;
Kd = 4.0;

%% --- SIMULATION PARAMETERS ---
dt        = 0.02;       % 20ms timestep (matches Arduino loop)
T_total   = 40.0;       % total sim time (s)
t         = 0:dt:T_total;
N         = length(t);

% Target: vertical upright = 90 deg = pi/2 rad
theta_target = pi/2;
KILL_ANGLE   = 60 * pi/180;   % 60 degrees in rad

% PWM min floor (maps to ~15/255 of max force)
PWM_MIN  = 15/255;
PWM_MAX  = 1.0;

%% --- IMPULSE SCHEDULE ---
% Random impulse every ~5 seconds, random magnitude and direction
rng(42);   % fixed seed for reproducibility
impulse_times = 5:5:T_total-2;
impulse_mag   = (rand(size(impulse_times)) + 1) ...
                .* (2*randi([0 1], size(impulse_times)) - 1);  % ±1..2 N·m impulse

%% --- STATE INITIALISATION ---
theta     = zeros(1, N);   % angle (rad)
omega     = zeros(1, N);   % angular velocity (rad/s)
theta(1)  = pi/2;          % start vertical
omega(1)  = 0;

% PID state
integral_err  = 0;
prev_error    = 0;

% Logging
torque_A  = zeros(1, N);
torque_B  = zeros(1, N);
pwm_A     = zeros(1, N);
pwm_B     = zeros(1, N);
pid_log   = zeros(1, N);
error_log = zeros(1, N);
impulse_log = zeros(1, N);

%% --- SIMULATION LOOP ---
for k = 1:N-1

    % 1. Current angle in degrees for PID (matches Arduino)
    theta_deg = theta(k) * 180/pi;
    target_deg = theta_target * 180/pi;   % 90.0

    % 2. Check for impulse at this timestep
    imp_torque = 0;
    for idx = 1:length(impulse_times)
        if abs(t(k) - impulse_times(idx)) < dt/2
            imp_torque = impulse_mag(idx);
            impulse_log(k) = impulse_mag(idx);
        end
    end

    % 3. PID (degrees, matches Arduino logic)
    error = target_deg - theta_deg;
    error_log(k) = error;

    integral_err = integral_err + error * dt;
    integral_err = max(-100, min(100, integral_err));  % anti-windup

    derivative = (error - prev_error) / dt;
    prev_error = error;

    pid_out = Kp*error + Ki*integral_err + Kd*derivative;
    pid_log(k) = pid_out;

    % 4. Motor mixing — opposed thrust, only one active at a time
    spd_A = 0; spd_B = 0;

    if abs(error) > KILL_ANGLE * 180/pi
        integral_err = 0;
        spd_A = 0; spd_B = 0;
    elseif pid_out > 0
        spd_A = min(max(pid_out/255 * TORQUE_RATIO, PWM_MIN), PWM_MAX);
        spd_B = PWM_MIN;
    else
        spd_A = PWM_MIN;
        spd_B = min(max(-pid_out/255, PWM_MIN), PWM_MAX);
    end

    pwm_A(k) = spd_A;
    pwm_B(k) = spd_B;

    % 5. Convert PWM → force → torque
    %    Motor A thrusts in +theta direction, Motor B in -theta direction
    F_A = spd_A * F_max;
    F_B = spd_B * F_max;

    tau_A =  F_A * dist_A;   % positive torque
    tau_B = -F_B * dist_B;   % negative torque (opposed)

    torque_A(k) = tau_A;
    torque_B(k) = tau_B;

    % 6. Equations of motion
    %    I*alpha = -m*g*L*sin(theta) + tau_A + tau_B + damping + impulse
    %    Note: for inverted pendulum, gravity is destabilising
    grav_torque  = -m * g * L * sin(theta(k));   % restoring (pulls to vertical if near pi/2 is wrong)
    % For inverted pendulum about a pivot at bottom:
    % theta = pi/2 is upright. Gravity torque = m*g*L*cos(theta) pulling toward hanging position
    grav_torque  = m * g * L * cos(theta(k));    % destabilising away from pi/2
    damp_torque  = -b * omega(k);

    alpha = (grav_torque + tau_A + tau_B + damp_torque + imp_torque) / I;

    % 7. Euler integration
    omega(k+1) = omega(k) + alpha * dt;
    theta(k+1) = theta(k) + omega(k+1) * dt;

    % Clamp to prevent runaway beyond physical limits
    theta(k+1) = max(0, min(pi, theta(k+1)));

end

% Convert to degrees for plotting
theta_deg_arr = theta * 180/pi;

%% =====================================================
%  FIGURE 1 — ANIMATION
%% =====================================================
fig1 = figure('Name','Pendulum Animation','Position',[100 100 600 620],'Color',[0.12 0.12 0.15]);
ax_anim = axes('Position',[0.05 0.05 0.9 0.9],'Color',[0.12 0.12 0.15]);
axis(ax_anim, 'equal');
xlim([-0.45 0.45]); ylim([-0.45 0.45]);
set(ax_anim,'XColor',[0.5 0.5 0.5],'YColor',[0.5 0.5 0.5],'GridColor',[0.3 0.3 0.3]);
grid(ax_anim,'on'); hold(ax_anim,'on');

% Pivot marker
plot(ax_anim, 0, 0, 'w+', 'MarkerSize', 12, 'LineWidth', 2);

% Pendulum rod
rod_line = line(ax_anim, [0 0],[0 0],'Color',[0.7 0.7 0.7],'LineWidth', 2.5);

% Pendulum bob
bob = plot(ax_anim, 0, L, 'o','MarkerSize',14,'MarkerFaceColor',[0.2 0.6 1.0],...
    'MarkerEdgeColor','w','LineWidth',1.5);

% Motor A marker (FAR)
motA = plot(ax_anim, 0, dist_A, 's','MarkerSize',10,'MarkerFaceColor',[1.0 0.5 0.1],...
    'MarkerEdgeColor','w','LineWidth',1);

% Motor B marker (CLOSE)
motB = plot(ax_anim, 0, dist_B, 's','MarkerSize',10,'MarkerFaceColor',[0.2 0.85 0.5],...
    'MarkerEdgeColor','w','LineWidth',1);

% Thrust arrows (quiver)
qA = quiver(ax_anim, 0, dist_A, 0, 0,'MaxHeadSize',0.8,'Color',[1.0 0.5 0.1],'LineWidth',2);
qB = quiver(ax_anim, 0, dist_B, 0, 0,'MaxHeadSize',0.8,'Color',[0.2 0.85 0.5],'LineWidth',2);

% Labels
legend(ax_anim,{'Pivot','Rod','CoM','Motor A (far)','Motor B (close)'},...
    'TextColor','w','Color',[0.2 0.2 0.25],'EdgeColor',[0.4 0.4 0.4],...
    'Location','northeast','FontSize',8);

title_txt = title(ax_anim,'','Color','w','FontSize',11,'FontWeight','normal');

% Impulse flash patch (full background flash)
imp_patch = patch(ax_anim,[-0.45 0.45 0.45 -0.45],[-0.45 -0.45 0.45 0.45],...
    [1 0.3 0.1],'FaceAlpha',0,'EdgeColor','none');

% Animate at real-time pace scaled to 20s display for 40s sim
% Each frame represents dt=0.02s; pause per frame scales to ~20s total wall time
skip = 3;
pause_per_frame = 20.0 / (N / skip);
for k = 1:skip:N
    th = theta(k);

    % Pendulum positions
    px = L * cos(th);   % horizontal
    py = L * sin(th);   % vertical  (pi/2 = straight up)
    pA = [dist_A*cos(th), dist_A*sin(th)];
    pB = [dist_B*cos(th), dist_B*sin(th)];

    % Update rod
    set(rod_line,'XData',[0 px],'YData',[0 py]);
    set(bob,'XData',px,'YData',py);
    set(motA,'XData',pA(1),'YData',pA(2));
    set(motB,'XData',pB(1),'YData',pB(2));

    % Thrust arrow direction (perpendicular to rod)
    perp = [-sin(th), cos(th)];
    arrowScale = 0.15;
    set(qA,'XData',pA(1),'YData',pA(2),...
        'UData', perp(1)*pwm_A(k)*arrowScale,...
        'VData', perp(2)*pwm_A(k)*arrowScale);
    set(qB,'XData',pB(1),'YData',pB(2),...
        'UData',-perp(1)*pwm_B(k)*arrowScale,...
        'VData',-perp(2)*pwm_B(k)*arrowScale);

    % Impulse flash
    if impulse_log(k) ~= 0
        set(imp_patch,'FaceAlpha',0.15);
    else
        fa = get(imp_patch,'FaceAlpha');
        set(imp_patch,'FaceAlpha',max(0, fa-0.03));
    end

    set(title_txt,'String', sprintf('t = %.2f s   |   θ = %.1f°   |   err = %.1f°',...
        t(k), theta_deg_arr(k), error_log(k)));

    drawnow limitrate;
    pause(pause_per_frame);
end

%% =====================================================
%  FIGURE 2 — ANGLE AND PID OUTPUT
%% =====================================================
fig2 = figure('Name','Angle and PID','Position',[720 300 780 500],'Color',[0.12 0.12 0.15]);
c_bg  = [0.12 0.12 0.15];
c_ax  = [0.18 0.18 0.22];
c_txt = [0.85 0.85 0.85];
c_grd = [0.28 0.28 0.32];

subplot_styles = @(ax) set(ax,'Color',c_ax,'XColor',c_txt,'YColor',c_txt,...
    'GridColor',c_grd,'GridAlpha',0.5,'FontSize',9,'Box','off');

% -- Panel 1: Angle --
ax1 = subplot(2,1,1);
subplot_styles(ax1); hold on; grid on;
plot(t, theta_deg_arr,'Color',[0.3 0.7 1.0],'LineWidth',1.5);
yline(90,'--','Color',[0.5 0.9 0.5],'LineWidth',1,'Label','Target 90°',...
    'LabelHorizontalAlignment','left','FontSize',8);
yline(90+60,':','Color',[1 0.4 0.3],'LineWidth',0.8);
yline(90-60,':','Color',[1 0.4 0.3],'LineWidth',0.8,'Label','Kill zone',...
    'LabelHorizontalAlignment','left','FontSize',8);
for idx = 1:length(impulse_times)
    xline(impulse_times(idx),'--','Color',[1 0.6 0.1],'Alpha',0.6,'LineWidth',0.8);
end
ylabel('Angle (°)','Color',c_txt,'FontSize',9);
title('Pendulum angle','Color',c_txt,'FontWeight','normal','FontSize',10);
ylim([0 180]);

% -- Panel 2: PID output --
ax2 = subplot(2,1,2);
subplot_styles(ax2); hold on; grid on;
plot(t, pid_log,'Color',[0.9 0.6 0.2],'LineWidth',1.2);
yline(0,'--','Color',c_txt,'LineWidth',0.8,'Alpha',0.4);
for idx = 1:length(impulse_times)
    xline(impulse_times(idx),'--','Color',[1 0.6 0.1],'Alpha',0.6,'LineWidth',0.8);
end
ylabel('PID output','Color',c_txt,'FontSize',9);
title('PID output','Color',c_txt,'FontWeight','normal','FontSize',10);
xlabel('Time (s)','Color',c_txt,'FontSize',9);

linkaxes([ax1 ax2],'x');
xlim([0 T_total]);
annotation(fig2,'textbox',[0.72 0.97 0.26 0.025],...
    'String','  ⎸ Impulse disturbance',...
    'Color',[1 0.6 0.1],'EdgeColor','none',...
    'BackgroundColor','none','FontSize',8,'FitBoxToText','on');
set(fig2,'Color',c_bg);

%% =====================================================
%  FIGURE 3 — MOTOR TORQUES
%% =====================================================
fig3 = figure('Name','Motor Torques','Position',[720 60 780 500],'Color',[0.12 0.12 0.15]);

% -- Panel 1: Motor A torque --
ax3 = subplot(2,1,1);
subplot_styles(ax3); hold on; grid on;
area(t, torque_A,'FaceColor',[1.0 0.5 0.1],'FaceAlpha',0.35,'EdgeColor',[1.0 0.5 0.1],'LineWidth',1);
for idx = 1:length(impulse_times)
    xline(impulse_times(idx),'--','Color',[1 0.6 0.1],'Alpha',0.6,'LineWidth',0.8);
end
ylabel('Torque (N·m)','Color',c_txt,'FontSize',9);
title('Motor A torque  (FAR — 30 cm)','Color',c_txt,'FontWeight','normal','FontSize',10);

% -- Panel 2: Motor B torque --
ax4 = subplot(2,1,2);
subplot_styles(ax4); hold on; grid on;
area(t, abs(torque_B),'FaceColor',[0.2 0.85 0.5],'FaceAlpha',0.35,'EdgeColor',[0.2 0.85 0.5],'LineWidth',1);
for idx = 1:length(impulse_times)
    xline(impulse_times(idx),'--','Color',[1 0.6 0.1],'Alpha',0.6,'LineWidth',0.8);
end
ylabel('Torque (N·m)','Color',c_txt,'FontSize',9);
title('Motor B torque  (CLOSE — 20.5 cm)','Color',c_txt,'FontWeight','normal','FontSize',10);
xlabel('Time (s)','Color',c_txt,'FontSize',9);

linkaxes([ax3 ax4],'x');
xlim([0 T_total]);
annotation(fig3,'textbox',[0.72 0.97 0.26 0.025],...
    'String','  ⎸ Impulse disturbance',...
    'Color',[1 0.6 0.1],'EdgeColor','none',...
    'BackgroundColor','none','FontSize',8,'FitBoxToText','on');
set(fig3,'Color',c_bg);

disp('=== Simulation complete ===');
fprintf('Impulse times: '); disp(impulse_times);
fprintf('Impulse magnitudes (N·m): '); disp(impulse_mag);