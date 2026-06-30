%% ============================================================
%  DC MOTOR SIMULATION  -  phone friendly (no Simulink needed)
%  Runs in MATLAB Mobile (Commands), MATLAB Online, or desktop.
%  Author: Musab Ibrahim
%  ------------------------------------------------------------
%  Electromechanical system: armature-controlled DC motor.
%    Electrical:  L*di/dt   = V  - R*i  - Ke*w        (Kirchhoff)
%    Mechanical:  J*dw/dt   = Kt*i - b*w - TL         (Newton)
%  States:  x = [ i ; w ]  (current, angular speed)
%  ============================================================
clear; clc;

% ---------- Motor parameters ----------
R  = 2.0;      % armature resistance        [ohm]
L  = 0.5e-3;   % armature inductance        [H]
Ke = 0.05;     % back-EMF constant          [V*s/rad]
Kt = 0.05;     % torque constant            [N*m/A]
J  = 1e-3;     % rotor inertia              [kg*m^2]
b  = 1e-4;     % viscous friction           [N*m*s]

% ---------- Inputs ----------
V     = 12;    % step armature voltage      [V]   applied at t = 0
TLmag = 0.05;  % load-torque magnitude      [N*m]
tLoad = 2.5;   % time the load is applied   [s]
Tend  = 5;     % simulation end time        [s]

% Load torque: a step that switches on at t = tLoad
TL = @(t) TLmag*(t >= tLoad);

% State derivative  dx/dt = f(t,x),  x = [i ; w]
f = @(t,x) [ ( V    - R*x(1) - Ke*x(2) ) / L ;     % di/dt  (electrical)
             ( Kt*x(1) - b*x(2) - TL(t) ) / J ];   % dw/dt  (mechanical)

% ---------- Solve ----------
% MaxStep stops the solver stepping over the load-torque step at t = tLoad.
opts  = odeset('RelTol',1e-6,'AbsTol',1e-8,'MaxStep',0.01);
[t,x] = ode45(f, [0 Tend], [0;0], opts);
i = x(:,1);          % armature current  [A]
w = x(:,2);          % angular speed     [rad/s]

% ---------- Plot ----------
figure('Name','DC Motor Open-Loop Response');
subplot(2,1,1);
plot(t, w, 'LineWidth', 2); grid on; hold on;
xline(tLoad, ':'); 
ylabel('\omega  [rad/s]');
title('DC Motor Open-Loop Step Response  -  Shaft Speed');

subplot(2,1,2);
plot(t, i, 'r', 'LineWidth', 2); grid on; hold on;
xline(tLoad, ':');
ylabel('current  i  [A]'); xlabel('time  t  [s]');
title('Armature Current  (start-up inrush, then load step)');

% ---------- Key numbers (printed to the command window) ----------
w_ss = Kt*V / (Kt*Ke + R*b);                 % theoretical no-load steady speed
fprintf('\n--- DC motor results ---\n');
fprintf('No-load steady speed   = %.1f rad/s  (%.0f rpm)\n', w_ss, w_ss*60/(2*pi));
fprintf('Peak start-up current  = %.2f A   (stall = V/R = %.2f A)\n', max(i), V/R);
fprintf('Speed just before load = %.1f rad/s\n', interp1(t,w,tLoad-1e-3));
fprintf('Speed at end (loaded)  = %.1f rad/s\n', w(end));
fprintf('Electrical time const  = L/R = %.4f s\n', L/R);
fprintf('Mech. time const (approx) = R*J/(Kt*Ke+R*b) = %.3f s\n', R*J/(Kt*Ke+R*b));


%% ============================================================
%  OPTIONAL EXTENSION  -  Closed-loop PI speed controller
%  Paste this second block AFTER running the block above.
%  Shows a controller (the part you would "rapid-prototype")
%  tracking a speed setpoint and rejecting the load disturbance.
%  ------------------------------------------------------------
wref = 150;            % speed setpoint            [rad/s]
Kp   = 0.5;            % proportional gain
Ki   = 4.0;            % integral gain
Vsat = 24;            % voltage limit             [V]

sat = @(u) max(-Vsat, min(Vsat, u));     % voltage saturation
% state z = [ i ; w ; e_int ]  (e_int = integral of speed error)
g = @(t,z) [ ( sat(Kp*(wref - z(2)) + Ki*z(3)) - R*z(1) - Ke*z(2) ) / L ;
             ( Kt*z(1) - b*z(2) - TL(t) ) / J ;
             ( wref - z(2) ) ];

[t2,z] = ode45(g, [0 Tend], [0;0;0], opts);

figure('Name','Closed-Loop PI Speed Control');
plot(t2, z(:,2), 'LineWidth', 2); grid on; hold on;
yline(wref, '--');
xline(tLoad, ':');
xlabel('time  t  [s]'); ylabel('\omega  [rad/s]');
title('Closed-Loop PI Speed Control  -  Tracking & Disturbance Rejection');
legend('motor speed','setpoint','Location','southeast');
