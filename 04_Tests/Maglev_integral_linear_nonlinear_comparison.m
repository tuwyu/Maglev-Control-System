%% MAGLEV SYSTEM
% Linear vs Nonlinear Integral Controller Comparison

%% Load Integral Controller

if ~isappdata(0,'Maglev_ActiveRun')
    Maglev_integral;
end

%% Run Nonlinear Simulink Model

out_int = sim('Maglev_integral_control');

%% Extract Nonlinear Simulation Results

t_nl_int = out_int.x_nl.Time;

position_nl_int = out_int.x_nl.Data(:)*1000;
velocity_nl_int = out_int.v_nl.Data(:);
current_nl_int = out_int.i_nl.Data(:);
voltage_nl_int = out_int.V_nl.Data(:);

t_v_nl = out_int.v_nl.Time;
t_i_nl = out_int.i_nl.Time;
t_V_nl = out_int.V_nl.Time;

%% Reference Position

reference_mm = (xe + reference_step)*1000;

tolerance_mm = 0.02*abs(reference_step)*1000;

%% Nonlinear Tracking Error

error_nl_int = reference_mm - position_nl_int;

%% Nonlinear Settling Time

last_outside_nl = find( ...
    abs(error_nl_int) > tolerance_mm, ...
    1,'last');

if isempty(last_outside_nl)

    Ts_nl_int = 0;

elseif last_outside_nl == length(t_nl_int)

    Ts_nl_int = NaN;

else

    Ts_nl_int = t_nl_int(last_outside_nl+1);

end

%% Nonlinear Maximum Overshoot

Mp_nl_int = max(0,max( ...
    sign(reference_step)* ...
    (position_nl_int-reference_mm))) ...
    /(abs(reference_step)*1000)*100;

%% Nonlinear Final Tracking Error

ess_nl_int = abs(error_nl_int(end));

%% Nonlinear Maximum Physical Values

position_peak_nl_int = max(position_nl_int);

velocity_peak_nl_int = max(abs(velocity_nl_int));

I_peak_nl_int = max(abs(current_nl_int));

V_peak_nl_int = max(abs(voltage_nl_int));

%% Performance Comparison Table

Parameters = {
    'Settling Time (s)'
    'Maximum Overshoot (%)'
    'Final Tracking Error (mm)'
    'Maximum Position (mm)'
    'Peak Velocity (mm/s)'
    'Peak Current (A)'
    'Peak Voltage (V)'
};

Linear = [
    Ts_integral
    Mp_integral
    ess_integral
    position_peak_integral
    velocity_peak_integral*1000
    I_peak_integral
    V_peak_integral
];

Nonlinear = [
    Ts_nl_int
    Mp_nl_int
    ess_nl_int
    position_peak_nl_int
    velocity_peak_nl_int*1000
    I_peak_nl_int
    V_peak_nl_int
];

Absolute_Difference = abs(Linear-Nonlinear);

Integral_Comparison_Table = table( ...
    Parameters,Linear,Nonlinear,Absolute_Difference);

disp(' ');
disp('===== LINEAR VS NONLINEAR COMPARISON =====');
disp(Integral_Comparison_Table);

%% Nonlinear Performance Verification

requirements_met_nl_int = ...
    Ts_nl_int <= Ts_desired && ...
    Mp_nl_int <= Mp_desired*100 && ...
    ess_nl_int <= ess_max*1000 && ...
    I_peak_nl_int <= Imax && ...
    V_peak_nl_int <= Vmax;

if requirements_met_nl_int

    disp('Nonlinear model satisfies all performance requirements.');

else

    disp('Nonlinear model does not satisfy all performance requirements.');

end

%% Plot Appearance

blue = [0.10 0.35 0.80];
red = [0.82 0.20 0.20];
green = [0.12 0.55 0.35];

%% Comparison Figure

fig_comparison = figure( ...
    'Color','w', ...
    'Name','Integral Controller Comparison', ...
    'Position',[100 100 1300 850]);

layout_comparison = tiledlayout(2,2, ...
    'TileSpacing','compact', ...
    'Padding','compact');

%% Ball Position Comparison

ax1 = nexttile;

hold on;

plot(t_integral,position_integral, ...
    'Color',blue,'LineWidth',2.2);

plot(t_nl_int,position_nl_int, ...
    '--','Color',red,'LineWidth',2);

yline(reference_mm,'--k','Reference');

yline(reference_mm+tolerance_mm, ...
    ':','Color',green,'HandleVisibility','off');

yline(reference_mm-tolerance_mm, ...
    ':','Color',green,'HandleVisibility','off');

title('Ball Position');

xlabel('Time (s)');
ylabel('Position (mm)');

legend('Linear','Nonlinear','Reference', ...
    'Location','southeast');

grid on;
box on;

hold off;

%% Velocity Comparison

ax2 = nexttile;

hold on;

plot(t_integral,velocity_integral*1000, ...
    'Color',blue,'LineWidth',2.2);

plot(t_v_nl,velocity_nl_int*1000, ...
    '--','Color',red,'LineWidth',2);

title('Ball Velocity');

xlabel('Time (s)');
ylabel('Velocity (mm/s)');

legend('Linear','Nonlinear','Location','best');

grid on;
box on;

hold off;

%% Current Comparison

ax3 = nexttile;

hold on;

plot(t_integral,current_integral, ...
    'Color',blue,'LineWidth',2.2);

plot(t_i_nl,current_nl_int, ...
    '--','Color',red,'LineWidth',2);

title('Coil Current');

xlabel('Time (s)');
ylabel('Current (A)');

legend('Linear','Nonlinear','Location','best');

grid on;
box on;

hold off;

%% Voltage Comparison

ax4 = nexttile;

hold on;

plot(t_integral,voltage_integral, ...
    'Color',blue,'LineWidth',2.2);

plot(t_V_nl,voltage_nl_int, ...
    '--','Color',red,'LineWidth',2);

title('Control Voltage');

xlabel('Time (s)');
ylabel('Voltage (V)');

legend('Linear','Nonlinear','Location','best');

grid on;
box on;

hold off;

%% General Figure Settings

linkaxes([ax1 ax2 ax3 ax4],'x');

xlim(ax1,[0 1]);

set([ax1 ax2 ax3 ax4], ...
    'FontSize',11,'FontName','Arial');

title(layout_comparison, ...
    'Maglev System - Linear vs Nonlinear Integral Control', ...
    'FontSize',15,'FontWeight','bold');

%% Save Comparison Results

writetable(Integral_Comparison_Table, ...
    Maglev_result_path('Integral_Linear_Nonlinear_Comparison.csv'));

save(Maglev_result_path('Integral_Linear_Nonlinear_Comparison.mat'), ...
    'Integral_Comparison_Table', ...
    'requirements_met_nl_int');



Maglev_export_figure(fig_comparison,'Integral_Linear_Nonlinear_Comparison.png');
