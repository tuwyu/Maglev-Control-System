function Maglev_final_comparison()

%% FINAL NONLINEAR CONTROLLER COMPARISON

xe = evalin('base','xe');
reference_step = evalin('base','reference_step');

Ts_desired = evalin('base','Ts_desired');
Mp_desired = evalin('base','Mp_desired');
ess_max = evalin('base','ess_max');
Imax = evalin('base','Imax');
Vmax = evalin('base','Vmax');

target = xe + reference_step;

%% Simulation Settings

noise_std_backup = evalin('base','noise_std');

restoreNoise = onCleanup(@() ...
    assignin('base','noise_std',noise_std_backup));

assignin('base','noise_std',0);

%% Run Nonlinear Simulink Models

out_pp_obs = evalin('base', ...
    'sim(''Maglev_observer_control'')');

out_lqr_obs = evalin('base', ...
    'sim(''Maglev_lqr_control'')');

clear restoreNoise;

outputs = {out_pp_obs,out_lqr_obs};

Controller = {
    'Pole Placement + Integral';
    'LQR + Integral'
};

%% Performance Analysis

Ts = zeros(2,1);
Mp = zeros(2,1);
Final_Error_mm = zeros(2,1);
RMSE_mm = zeros(2,1);
Peak_Current_A = zeros(2,1);
Peak_Voltage_V = zeros(2,1);

for k = 1:2

    t_test = outputs{k}.x_nl.Time(:);
    x_test = outputs{k}.x_nl.Data(:);
    i_test = outputs{k}.i_nl.Data(:);
    V_test = outputs{k}.V_nl.Data(:);

    info = stepinfo(x_test,t_test,target,xe, ...
        'SettlingTimeThreshold',0.02);

    Ts(k) = info.SettlingTime;
    Mp(k) = info.Overshoot;

    Final_Error_mm(k) = ...
        abs(target-x_test(end))*1000;

    RMSE_mm(k) = ...
        sqrt(mean((target-x_test).^2))*1000;

    Peak_Current_A(k) = max(abs(i_test));
    Peak_Voltage_V(k) = max(abs(V_test));

end

%% Performance Requirements

Requirements_Met = ...
    isfinite(Ts) & isfinite(Mp) & ...
    Ts <= Ts_desired & ...
    Mp <= Mp_desired*100 & ...
    Final_Error_mm <= ess_max*1000 & ...
    Peak_Current_A <= Imax & ...
    Peak_Voltage_V <= Vmax;

Comparison = table(Controller,Ts,Mp, ...
    Final_Error_mm,RMSE_mm, ...
    Peak_Current_A,Peak_Voltage_V, ...
    Requirements_Met);

%% Command Window Results

fprintf('\n===== FINAL NONLINEAR COMPARISON =====\n');

fprintf('Full-Order State Observer: Active\n');
fprintf('Measurement Noise: Disabled\n');
fprintf('External Disturbance: None\n');

fprintf('Reference Position: %.2f mm\n', ...
    target*1000);

disp(Comparison);

if all(Requirements_Met)

    disp('Both controllers satisfy all performance requirements.');

else

    disp('One or more performance requirements are not satisfied.');

end

%% Performance Improvement

Ts_improvement = ...
    (Ts(1)-Ts(2))/Ts(1)*100;

Mp_improvement = ...
    (Mp(1)-Mp(2))/Mp(1)*100;

fprintf('\nLQR Settling Time Improvement: %.2f %%\n', ...
    Ts_improvement);

fprintf('LQR Overshoot Reduction: %.2f %%\n', ...
    Mp_improvement);

%% Reference Tracking Comparison Figure

fig_final = figure( ...
    'Color','w', ...
    'Name','Final Nonlinear Controller Comparison', ...
    'NumberTitle','off');

plot(out_pp_obs.x_nl.Time, ...
    out_pp_obs.x_nl.Data(:)*1000, ...
    'b','LineWidth',1.8);

hold on;

plot(out_lqr_obs.x_nl.Time, ...
    out_lqr_obs.x_nl.Data(:)*1000, ...
    'r--','LineWidth',1.8);

yline(target*1000,'k:', ...
    'Reference','LineWidth',1.5);

grid on;
box on;

xlabel('Time (s)');
ylabel('Position (mm)');

title('Observer-Based Nonlinear Reference Tracking');

legend('Pole Placement + Integral', ...
    'LQR + Integral', ...
    'Reference','Location','best');

ax = gca;
ax.Toolbar.Visible = 'off';

drawnow;

%% Save Results

writetable(Comparison,Maglev_result_path( ...
    'Final_Nonlinear_Controller_Comparison.csv'));

save(Maglev_result_path( ...
    'Final_Nonlinear_Controller_Comparison.mat'), ...
    'Comparison','out_pp_obs','out_lqr_obs', ...
    'Ts_improvement','Mp_improvement');

Maglev_export_figure(fig_final, ...
    'Final_Nonlinear_Controller_Comparison.png');

%% Export Variables to Workspace

assignin('base','out_pp_obs',out_pp_obs);
assignin('base','out_lqr_obs',out_lqr_obs);
assignin('base','Final_Nonlinear_Comparison',Comparison);
assignin('base','Comparison',Comparison);

end