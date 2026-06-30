function build_DC_Motor_Simulink()
% BUILD_DC_MOTOR_SIMULINK
% Programmatically builds a Simulink model of an armature-controlled DC motor,
% saves it as DC_Motor.slx, simulates it, and plots speed + current.
%
% ============================================================
%  HOW TO USE  (needs MATLAB + Simulink: desktop OR MATLAB Online)
%   1) Put this file in your current folder.
%   2) In the Command Window type:   build_DC_Motor_Simulink
%      then press Enter.
%   It creates and opens DC_Motor.slx, runs it, and plots the results.
%  ------------------------------------------------------------
%  Equations implemented (pure integrator form, no Transfer Fcn blocks):
%     L*di/dt = V  - R*i  - Ke*w        ->  i = (1/L)∫(V - R*i - Ke*w) dt
%     J*dw/dt = Kt*i - b*w - TL         ->  w = (1/J)∫(Kt*i - b*w - TL) dt
% ============================================================

model = 'DC_Motor';

% --- make the script safely re-runnable ---
if bdIsLoaded(model), close_system(model, 0); end
if exist([model '.slx'], 'file'), delete([model '.slx']); end

% ---------- numeric parameters (written as literals into the blocks) ----------
R  = 2.0;      L  = 0.5e-3;   Ke = 0.05;
Kt = 0.05;     J  = 1e-3;     b  = 1e-4;
V  = 12;       TLmag = 0.05;  tLoad = 2.5;   Tend = 5;

% ---------- create the model ----------
new_system(model);
open_system(model);

add = @(src,name,pos) add_block(src, [model '/' name], 'Position', pos);

% Forward path: Vin -> SumE -> 1/L -> IntE(i) -> Kt -> SumM -> 1/J -> IntM(w)
add('simulink/Sources/Step',            'Vin',   [30  120  70  160]);
add('simulink/Math Operations/Sum',     'SumE',  [120 118  150 162]);
add('simulink/Math Operations/Gain',    'InvL',  [190 122  240 158]);
add('simulink/Continuous/Integrator',   'IntE',  [280 120  320 160]);
add('simulink/Math Operations/Gain',    'KtG',   [360 122  410 158]);   % torque = Kt*i
add('simulink/Math Operations/Sum',     'SumM',  [460 118  490 162]);
add('simulink/Math Operations/Gain',    'InvJ',  [530 122  580 158]);
add('simulink/Continuous/Integrator',   'IntM',  [620 120  660 160]);

% Feedback / coupling gains
add('simulink/Math Operations/Gain',    'RG',    [280 230  320 270]);   % R*i  -> SumE
add('simulink/Math Operations/Gain',    'KeG',   [280 320  320 360]);   % Ke*w -> SumE
add('simulink/Math Operations/Gain',    'bG',    [530 230  570 270]);   % b*w  -> SumM
add('simulink/Sources/Step',            'TLin',  [360 320  410 360]);   % load torque -> SumM

% Sinks
add('simulink/Sinks/Out1',              'omega',   [720 120 760 160]);  % output 1 = speed
add('simulink/Sinks/Out1',              'current', [460 230 500 270]);  % output 2 = current
add('simulink/Sinks/Scope',             'SpeedScope',   [720  60 760 100]);
add('simulink/Sinks/Scope',             'CurrentScope', [460 300 500 340]);

% ---------- block parameters ----------
% Two summing junctions, rectangular for clear +/- labels.
set_param([model '/SumE'], 'IconShape','rectangular', 'Inputs','+--');  % V - R*i - Ke*w
set_param([model '/SumM'], 'IconShape','rectangular', 'Inputs','+--');  % Kt*i - b*w - TL

% Gains (literal numeric values so the model is fully self-contained).
set_param([model '/InvL'], 'Gain', num2str(1/L,'%.12g'));
set_param([model '/InvJ'], 'Gain', num2str(1/J,'%.12g'));
set_param([model '/KtG'],  'Gain', num2str(Kt ,'%.12g'));
set_param([model '/RG'],   'Gain', num2str(R  ,'%.12g'));
set_param([model '/KeG'],  'Gain', num2str(Ke ,'%.12g'));
set_param([model '/bG'],   'Gain', num2str(b  ,'%.12g'));

% Mirror feedback gains so the arrows point back toward the summers (cosmetic).
set_param([model '/RG'],  'Orientation','left');
set_param([model '/KeG'], 'Orientation','left');
set_param([model '/bG'],  'Orientation','left');

% Step sources.
set_param([model '/Vin'],  'Time','0', 'Before','0', 'After', num2str(V));
set_param([model '/TLin'], 'Time', num2str(tLoad), 'Before','0', 'After', num2str(TLmag));

% Name the output ports.
set_param([model '/omega'],   'Port','1');
set_param([model '/current'], 'Port','2');

% ---------- wiring (autorouting on; branches made by repeated add_line) ----------
L_ = @(s,d) add_line(model, s, d, 'autorouting','on');

L_('Vin/1','SumE/1');
L_('SumE/1','InvL/1');
L_('InvL/1','IntE/1');

L_('IntE/1','KtG/1');         % i -> Kt
L_('KtG/1','SumM/1');
L_('SumM/1','InvJ/1');
L_('InvJ/1','IntM/1');

L_('IntM/1','omega/1');       % w out
L_('IntM/1','SpeedScope/1');  % branch w
L_('IntM/1','KeG/1');         % branch w -> Ke
L_('IntM/1','bG/1');          % branch w -> b

L_('KeG/1','SumE/3');
L_('bG/1','SumM/2');

L_('IntE/1','RG/1');          % branch i -> R
L_('RG/1','SumE/2');
L_('IntE/1','current/1');     % branch i out
L_('IntE/1','CurrentScope/1');% branch i

L_('TLin/1','SumM/3');        % load torque -> SumM

% ---------- solver / logging configuration ----------
set_param(model, 'SolverType','Variable-step', 'Solver','ode45', ...
                 'RelTol','1e-6', 'MaxStep','0.01', 'StopTime', num2str(Tend));
set_param(model, 'SaveOutput','on',  'OutputSaveName','yout', 'SaveFormat','StructureWithTime', ...
                 'SaveTime','on',    'TimeSaveName','tout');

% tidy + save
set_param(model, 'ZoomFactor','FitSystem');
save_system(model);
fprintf('Model built and saved as %s.slx\n', model);

% ---------- simulate and plot ----------
try
    out = sim(model);
    tt = out.tout;
    w  = out.yout.signals(1).values;   % Outport 1 = speed
    i  = out.yout.signals(2).values;   % Outport 2 = current

    figure('Name','DC_Motor Simulink results');
    subplot(2,1,1);
    plot(tt, w, 'LineWidth', 2); grid on; hold on; xline(tLoad, ':');
    ylabel('\omega  [rad/s]');
    title('DC Motor (Simulink) - Shaft Speed');
    subplot(2,1,2);
    plot(tt, i, 'r', 'LineWidth', 2); grid on; hold on; xline(tLoad, ':');
    ylabel('current  i  [A]'); xlabel('time  t  [s]');
    title('Armature Current');

    w_ss = Kt*V/(Kt*Ke + R*b);
    fprintf('No-load steady speed = %.1f rad/s (%.0f rpm) | peak current = %.2f A\n', ...
            w_ss, w_ss*60/(2*pi), max(i));
catch ME
    warning('Model built and saved, but the auto-simulation step failed: %s', ME.message);
    fprintf('Open %s.slx and press Run to simulate manually.\n', model);
end
end
