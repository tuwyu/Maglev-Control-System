%% MAGLEV SYSTEM - Linear vs Nonlinear Comparison

%% Load Linear Controller Results

if ~isappdata(0,'Maglev_ActiveRun')
    Maglev_poleplacement;
end

%% Run Nonlinear Simulink Model

out_sf = sim('Maglev_statefeedback');

%% Extract Nonlinear Simulation Data

t_nl = out_sf.x_nl.Time;

position_nl = out_sf.x_nl.Data*1000;

velocity_nl = out_sf.v_nl.Data;

current_nl = out_sf.i_nl.Data;

voltage_nl = out_sf.V_nl.Data;
%% Linear vs Nonlinear Response Comparison

fig_comparison = figure('Color','w', ...
    'Position',[100 100 1200 850]);

layout_comparison = tiledlayout(2,2, ...
    'TileSpacing','compact', ...
    'Padding','compact');

%% Position Comparison

nexttile;

plot(t_cl,position_cl,'b','LineWidth',2.2);

hold on;

plot(t_nl,position_nl,'--r','LineWidth',1.8);

yline(xe*1000,':k','Reference', ...
    'HandleVisibility','off');

title('Ball Position');
xlabel('Time (s)');
ylabel('Position (mm)');

legend('Linear MATLAB','Nonlinear Simulink');

grid on;
box on;
hold off;

%% Velocity Comparison

nexttile;

plot(t_cl,velocity_cl*1000, ...
    'b','LineWidth',2.2);

hold on;

plot(out_sf.v_nl.Time,velocity_nl*1000, ...
    '--r','LineWidth',1.8);

title('Ball Velocity');
xlabel('Time (s)');
ylabel('Velocity (mm/s)');

legend('Linear MATLAB','Nonlinear Simulink');

grid on;
box on;
hold off;

%% Current Comparison

nexttile;

plot(t_cl,current_cl,'b','LineWidth',2.2);

hold on;

plot(out_sf.i_nl.Time,current_nl, ...
    '--r','LineWidth',1.8);

title('Coil Current');
xlabel('Time (s)');
ylabel('Current (A)');

legend('Linear MATLAB','Nonlinear Simulink');

grid on;
box on;
hold off;

%% Voltage Comparison

nexttile;

plot(t_cl,voltage_cl,'b','LineWidth',2.2);

hold on;

plot(out_sf.V_nl.Time,voltage_nl, ...
    '--r','LineWidth',1.8);

title('Control Voltage');
xlabel('Time (s)');
ylabel('Voltage (V)');

legend('Linear MATLAB','Nonlinear Simulink');

grid on;
box on;
hold off;

%% General Figure Title

title(layout_comparison, ...
    'Maglev System - Linear vs Nonlinear Model Comparison', ...
    'FontSize',15,'FontWeight','bold');

Maglev_export_figure(fig_comparison,'Linear_Nonlinear_Comparison.png');
%% Nonlinear Numerical Performance Analysis

% Initial position deviation [mm]
initial_deviation_nl = position_nl(1)-xe*1000;

% Position error [mm]
error_nl = position_nl-xe*1000;

% Settling tolerance
tolerance_nl = 0.02*abs(initial_deviation_nl);

% Settling time
last_nl = find(abs(error_nl)>tolerance_nl,1,'last');

if isempty(last_nl)

    Ts_nl = 0;

elseif last_nl == length(t_nl)

    Ts_nl = NaN;

else

    Ts_nl = t_nl(last_nl+1);

end

% Maximum overshoot
Mp_nl = max(0,-min(sign(initial_deviation_nl)* ...
    error_nl))/abs(initial_deviation_nl)*100;

% Final position error
ess_nl = abs(error_nl(end));

% Peak values
I_peak_nl = max(abs(current_nl));

V_peak_nl = max(abs(voltage_nl));

velocity_peak_nl = max(abs(velocity_nl));

%% Comparison Table

Metric = {
    'Settling Time (s)';
    'Overshoot (%)';
    'Final Error (mm)';
    'Peak Velocity (mm/s)';
    'Peak Current (A)';
    'Peak Voltage (V)'};

Linear_MATLAB = [
    Ts_actual;
    Mp_actual;
    ess_actual;
    velocity_peak*1000;
    I_peak;
    V_peak];

Nonlinear_Simulink = [
    Ts_nl;
    Mp_nl;
    ess_nl;
    velocity_peak_nl*1000;
    I_peak_nl;
    V_peak_nl];

Comparison_Table = table( ...
    Metric,Linear_MATLAB,Nonlinear_Simulink);

disp('===== LINEAR VS NONLINEAR COMPARISON =====');

disp(Comparison_Table);

%% Save Comparison Results

writetable(Comparison_Table, ...
    Maglev_result_path('Linear_Nonlinear_Comparison.csv'));

save(Maglev_result_path('Linear_Nonlinear_Comparison.mat'), ...
    'Comparison_Table');
