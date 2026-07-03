// dc_motor_ode.sce — Armature-Controlled DC Motor, Scilab 2026.1.0
// Run: exec('dc_motor_ode.sce', -1)
// Output: two-panel plot window  +  dc_motor_ode_result.png  +  printed numbers
clear; clc;

// ---- Parameters ----
R  = 2.0;      L  = 0.5e-3;
Ke = 0.05;     Kt = 0.05;
J  = 1e-3;     b  = 1e-4;
V  = 12;       TL = 0.05;     tStep = 2.5;

// ---- State equations: x = [i ; ω] ----
// Electrical:  L·di/dt = V − R·i − Ke·ω
// Mechanical:  J·dω/dt = Kt·i − b·ω − TL
function dx = motor(t, x)
    Tload = 0;
    if t >= tStep then Tload = TL; end
    dx = [(V - R*x(1) - Ke*x(2))/L ;
          (Kt*x(1) - b*x(2) - Tload)/J];
endfunction

// ---- Time grid (0.5 ms step captures the fast electrical inrush) ----
x0 = [0; 0];
t  = 0:0.0005:5;

// ---- Integration split at load-step discontinuity (solver robustness) ----
t1 = t(t <  tStep);
t2 = t(t >= tStep);
X1 = ode(x0, 0, t1, motor);
X2 = ode(X1(:,$), t1($), t2, motor);
X  = [X1, X2];
i  = X(1,:);   w = X(2,:);

// ---- Plot ----
scf(0); clf;
subplot(2,1,1);
  plot(t, w, 'b-'); xgrid;
  plot([tStep tStep], [0 max(w)*1.05], 'r--');
  xlabel('Time (s)'); ylabel('\omega (rad/s)');
  xtitle('DC Motor — Shaft Speed');
  legend('\omega(t)', 'load step @ 2.5 s', 4);
subplot(2,1,2);
  plot(t, i, 'g-'); xgrid;
  plot([tStep tStep], [0 max(i)*1.05], 'r--');
  xlabel('Time (s)'); ylabel('i (A)');
  xtitle('DC Motor — Armature Current');
  legend('i(t)', 'load step @ 2.5 s', 4);

// ---- Save figure as PNG ----
xs2png(0, 'dc_motor_ode_result.png');

// ---- Key numbers ----
mprintf('\n====== DC Motor results ======\n');
mprintf('No-load steady speed   = %.1f rad/s  (expected ~222)\n', w(size(t1,'*')));
mprintf('No-load steady current = %.3f A      (expected ~0.44)\n', i(size(t1,'*')));
mprintf('Loaded steady speed    = %.1f rad/s  (expected ~185)\n', w($));
mprintf('Loaded steady current  = %.3f A      (expected ~1.44)\n', i($));
mprintf('Peak inrush current    = %.2f A      (expected ~6.0)\n', max(i));
mprintf('================================\n');
