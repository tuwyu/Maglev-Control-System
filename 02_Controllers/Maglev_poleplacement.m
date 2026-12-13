%% MAGLEV SYSTEM - Pole Placement Controller

%% Load Linearized Model

if ~isappdata(0,'Maglev_ActiveRun')
    Maglev_linearization;
end

%% Performance Requirements

Ts_desired = 0.3;
Mp_desired = 0.10;
ess_max = 0.00001;

reference_step = 0.0005;

Vmax = 24;

%% Selected Pole Design Specifications

Ts_design = 0.25;
Mp_design = 0.05;

pole_factor = 7;

%% Damping Ratio Calculation

zeta = -log(Mp_design) / ...
    sqrt(pi^2 + log(Mp_design)^2);

disp('Damping Ratio:');
disp(zeta);

%% Natural Frequency Calculation

wn = 4 / (zeta * Ts_design);

disp('Natural Frequency [rad/s]:');
disp(wn);

%% Desired Closed-Loop Pole Selection

p1 = -zeta*wn + 1i*wn*sqrt(1-zeta^2);
p2 = conj(p1);
p3 = pole_factor * real(p1);

desired_poles = [p1 p2 p3];

disp('Desired Closed-Loop Poles:');
disp(desired_poles);

%% State Feedback Gain Calculation

K = place(A,B,desired_poles);

disp('State Feedback Gain Matrix:');
disp(K);

%% Closed-Loop Stability Verification

Acl = A - B*K;

disp('Closed-Loop System Matrix:');
disp(Acl);

closed_loop_poles = eig(Acl);
open_loop_poles = eig(A);

disp('Actual Closed-Loop Poles:');
disp(closed_loop_poles);

stable_cl = all(real(closed_loop_poles) < 0);

if stable_cl
    disp('The closed-loop system is stable.');
else
    disp('The closed-loop system is unstable.');
end

%% Closed-Loop Simulation

sys_closed = ss(Acl,B,C,D);

% Initial state deviations
dx0 = [0.0001; 0; 0];

% Simulation time
t = 0:0.001:1;

% Initial condition response
[y_cl,t_cl,X_cl] = initial(sys_closed,dx0,t);

%% Physical State Calculations

position_cl = (xe + y_cl)*1000;

velocity_cl = ve + X_cl(:,2);

current_cl = ie + X_cl(:,3);

%% Control Voltage Calculation

delta_u = -X_cl*K';

voltage_cl = Ve + delta_u;

%% Numerical Performance Analysis

position_error = abs(y_cl);

% Settling tolerance: 2% of initial position deviation
tolerance = 0.02 * abs(dx0(1));

% Settling time
last_outside = find(position_error > tolerance,1,'last');

if isempty(last_outside)
    Ts_actual = 0;
elseif last_outside == length(t_cl)
    Ts_actual = NaN;
else
    Ts_actual = t_cl(last_outside + 1);
end

% Overshoot relative to initial position deviation
Mp_actual = max(0,-min(sign(dx0(1))*y_cl)) ...
    / abs(dx0(1))*100;

% Final position error [mm]
ess_actual = abs(y_cl(end))*1000;

% Peak values
I_peak = max(abs(current_cl));
V_peak = max(abs(voltage_cl));
velocity_peak = max(abs(velocity_cl));

% Position reference and tolerance limits [mm]
reference_mm = xe*1000;

lower_tolerance = (xe-tolerance)*1000;
upper_tolerance = (xe+tolerance)*1000;

%% Performance Requirements Verification

requirements_met = stable_cl && ...
    Ts_actual <= Ts_desired && ...
    Mp_actual <= Mp_desired*100 && ...
    ess_actual <= ess_max*1000 && ...
    I_peak <= Imax && ...
    V_peak <= Vmax;

%% Display Performance Results

fprintf('\n===== PERFORMANCE RESULTS =====\n');

fprintf('Settling Time: %.4f s\n',Ts_actual);
fprintf('Maximum Overshoot: %.2f %%\n',Mp_actual);
fprintf('Final Position Error: %.9f mm\n',ess_actual);
fprintf('Maximum Velocity: %.6f m/s\n',velocity_peak);
fprintf('Maximum Current: %.4f A\n',I_peak);
fprintf('Maximum Voltage: %.4f V\n',V_peak);

if requirements_met
    disp('All performance requirements are satisfied.');
else
    disp('Some performance requirements are not satisfied.');
end

%% Plot Appearance Settings

blue = [0.10 0.35 0.80];
red = [0.82 0.20 0.20];
green = [0.12 0.55 0.35];

%% FIGURE 1 - Open-Loop vs Closed-Loop Poles

fig1 = figure('Color','w', ...
    'Name','Pole Distribution', ...
    'Position',[100 100 1050 600]);

ax1 = axes(fig1);

hold(ax1,'on');

% Automatic axis limits
all_poles = [open_loop_poles; closed_loop_poles];

xmin = 10*floor((min([real(all_poles);0])-10)/10);
xmax = 10*ceil((max([real(all_poles);0])+10)/10);

ymax = max(25, ...
    10*ceil((max(abs(imag(all_poles)))+5)/10));

% Stable region
patch(ax1,[xmin 0 0 xmin], ...
    [-ymax -ymax ymax ymax], ...
    [0.90 0.96 0.92], ...
    'EdgeColor','none', ...
    'HandleVisibility','off');

% Unstable region
patch(ax1,[0 xmax xmax 0], ...
    [-ymax -ymax ymax ymax], ...
    [1.00 0.92 0.92], ...
    'EdgeColor','none', ...
    'HandleVisibility','off');

xline(ax1,0,'--k','HandleVisibility','off');
yline(ax1,0,'--k','HandleVisibility','off');

% Open-loop poles
h_open = plot(ax1,real(open_loop_poles), ...
    imag(open_loop_poles),'x', ...
    'Color',red, ...
    'MarkerSize',12,'LineWidth',2.5);

% Closed-loop poles
h_closed = plot(ax1,real(closed_loop_poles), ...
    imag(closed_loop_poles),'x', ...
    'Color',blue, ...
    'MarkerSize',12,'LineWidth',2.5);

% Display closed-loop pole values
for j = 1:length(closed_loop_poles)

    p = closed_loop_poles(j);

    if abs(imag(p)) < 1e-6
        pole_label = sprintf('%.2f',real(p));
    else
        pole_label = sprintf('%.2f %+.2fj', ...
            real(p),imag(p));
    end

    text(ax1,real(p),imag(p)+2,pole_label, ...
        'HorizontalAlignment','center', ...
        'FontSize',10, ...
        'FontWeight','bold', ...
        'Color',blue);

end

% Region labels
text(ax1,xmin/2,ymax-2,'STABLE REGION', ...
    'HorizontalAlignment','center', ...
    'FontWeight','bold','Color',green);

text(ax1,xmax/2,ymax-2,'UNSTABLE REGION', ...
    'HorizontalAlignment','center', ...
    'FontWeight','bold','Color',red);

xlabel(ax1,'Real Axis (s^{-1})');
ylabel(ax1,'Imaginary Axis (s^{-1})');

title(ax1,'Open-Loop vs Closed-Loop Pole Distribution');

subtitle(ax1,sprintf( ...
    'Maglev System | Pole Factor = %d',pole_factor));

legend(ax1,[h_open h_closed], ...
    {'Open-Loop Poles','Closed-Loop Poles'}, ...
    'Location','southwest');

xlim(ax1,[xmin xmax]);
ylim(ax1,[-ymax ymax]);

set(ax1,'FontSize',12,'FontName','Arial');

grid(ax1,'on');
box(ax1,'on');

hold(ax1,'off');

%% FIGURE 2 - Closed-Loop Position Response

fig2 = figure('Color','w', ...
    'Name','Position Response', ...
    'Position',[100 100 1350 600]);

layout2 = tiledlayout(fig2,1,2, ...
    'TileSpacing','compact', ...
    'Padding','compact');

% Select center of zoom region
if isnan(Ts_actual)
    zoom_center = Ts_desired;
else
    zoom_center = Ts_actual;
end

zoom_start = max(t_cl(1),zoom_center-0.08);
zoom_end = min(t_cl(end),zoom_center+0.15);

for panel = 1:2

    ax = nexttile(layout2);

    hold(ax,'on');

    % Tolerance band
    h_band = patch(ax, ...
        [t_cl(1) t_cl(end) t_cl(end) t_cl(1)], ...
        [lower_tolerance lower_tolerance ...
         upper_tolerance upper_tolerance], ...
        green,'FaceAlpha',0.13, ...
        'EdgeColor','none');

    % Position response
    h_position = plot(ax,t_cl,position_cl, ...
        'Color',blue,'LineWidth',2.3);

    % Position reference
    h_reference = yline(ax,reference_mm, ...
        '--k','LineWidth',1.2);

    % Tolerance boundaries
    yline(ax,lower_tolerance,':', ...
        'Color',green, ...
        'HandleVisibility','off');

    yline(ax,upper_tolerance,':', ...
        'Color',green, ...
        'HandleVisibility','off');

    % Desired settling time
    h_target = xline(ax,Ts_desired,'--', ...
        'Color',red,'LineWidth',1.5);

    % Actual settling time
    if ~isnan(Ts_actual)

        h_actual = xline(ax,Ts_actual,'-.', ...
            'Color',green,'LineWidth',1.8);

        idx_settle = find(t_cl >= Ts_actual,1);

        plot(ax,t_cl(idx_settle), ...
            position_cl(idx_settle),'o', ...
            'MarkerFaceColor',green, ...
            'MarkerEdgeColor',green, ...
            'MarkerSize',7, ...
            'HandleVisibility','off');

    end

    xlabel(ax,'Time (s)');
    ylabel(ax,'Ball Position (mm)');

    if panel == 1

        title(ax,'Full Position Response');

        subtitle(ax,sprintf( ...
            'Settling Time = %.3f s | Overshoot = %.2f %%', ...
            Ts_actual,Mp_actual));

        xlim(ax,[t_cl(1) t_cl(end)]);

        if ~isnan(Ts_actual)

            legend(ax, ...
                [h_position h_reference h_band ...
                 h_target h_actual], ...
                {'Ball Position','Reference', ...
                 '2% Tolerance Band', ...
                 'Target Settling Time', ...
                 'Actual Settling Time'}, ...
                'Location','northeast');

        else

            legend(ax, ...
                [h_position h_reference h_band h_target], ...
                {'Ball Position','Reference', ...
                 '2% Tolerance Band', ...
                 'Target Settling Time'}, ...
                'Location','northeast');

        end

    else

        title(ax,'Settling Region - Zoomed');

        subtitle(ax,sprintf( ...
            'Tolerance Band: %.3f - %.3f mm', ...
            lower_tolerance,upper_tolerance));

        xlim(ax,[zoom_start zoom_end]);

        zoom_idx = t_cl >= zoom_start & ...
                   t_cl <= zoom_end;

        zoom_values = [position_cl(zoom_idx); ...
            lower_tolerance;upper_tolerance];

        zoom_min = min(zoom_values);
        zoom_max = max(zoom_values);

        padding = max(0.0005, ...
            0.15*(zoom_max-zoom_min));

        ylim(ax,[zoom_min-padding zoom_max+padding]);

    end

    set(ax,'FontSize',11,'FontName','Arial');

    grid(ax,'on');
    box(ax,'on');

    hold(ax,'off');

end

title(layout2,'Maglev System - Closed-Loop Position Response', ...
    'FontSize',15,'FontWeight','bold');

%% FIGURE 3 - Velocity, Current and Voltage

fig3 = figure('Color','w', ...
    'Name','Closed-Loop System Responses', ...
    'Position',[100 100 1100 850]);

layout3 = tiledlayout(fig3,3,1, ...
    'TileSpacing','compact', ...
    'Padding','compact');

%% Velocity Response

ax_v = nexttile(layout3);

plot(ax_v,t_cl,velocity_cl*1000, ...
    'Color',blue,'LineWidth',2.2);

yline(ax_v,ve*1000,'--k');

title(ax_v,'Velocity Response');

subtitle(ax_v,sprintf( ...
    'Peak absolute velocity: %.4f mm/s', ...
    velocity_peak*1000));

ylabel(ax_v,'Velocity (mm/s)');

xlim(ax_v,[t_cl(1) t_cl(end)]);

grid(ax_v,'on');
box(ax_v,'on');

%% Coil Current Response

ax_i = nexttile(layout3);

plot(ax_i,t_cl,current_cl, ...
    'Color',blue,'LineWidth',2.2);

yline(ax_i,ie,'--k','Equilibrium Current');

title(ax_i,'Coil Current Response');

subtitle(ax_i,sprintf( ...
    'Peak: %.4f A | Current Limit: %.2f A', ...
    I_peak,Imax));

ylabel(ax_i,'Current (A)');

% Automatic detailed current axis
I_min_plot = min([current_cl;ie]);
I_max_plot = max([current_cl;ie]);

I_padding = max(0.002, ...
    0.15*(I_max_plot-I_min_plot));

ylim(ax_i,[I_min_plot-I_padding ...
           I_max_plot+I_padding]);

xlim(ax_i,[t_cl(1) t_cl(end)]);

grid(ax_i,'on');
box(ax_i,'on');

%% Control Voltage Response

ax_u = nexttile(layout3);

plot(ax_u,t_cl,voltage_cl, ...
    'Color',blue,'LineWidth',2.2);

yline(ax_u,Ve,'--k','Equilibrium Voltage');

title(ax_u,'Control Voltage Response');

subtitle(ax_u,sprintf( ...
    'Peak: %.4f V | Assumed Limit: +/- %.0f V', ...
    V_peak,Vmax));

ylabel(ax_u,'Voltage (V)');
xlabel(ax_u,'Time (s)');

% Automatic detailed voltage axis
V_min_plot = min([voltage_cl;Ve]);
V_max_plot = max([voltage_cl;Ve]);

V_padding = max(0.1, ...
    0.15*(V_max_plot-V_min_plot));

ylim(ax_u,[V_min_plot-V_padding ...
           V_max_plot+V_padding]);

xlim(ax_u,[t_cl(1) t_cl(end)]);

grid(ax_u,'on');
box(ax_u,'on');

% Synchronize time axes
linkaxes([ax_v ax_i ax_u],'x');

set([ax_v ax_i ax_u], ...
    'FontSize',11,'FontName','Arial');

title(layout3,'Maglev System - Closed-Loop Responses', ...
    'FontSize',15,'FontWeight','bold');

%% Save All Figures

figure_handles = [fig1 fig2 fig3];

figure_names = { ...
    'Pole_Comparison_Selected.png', ...
    'Closed_Loop_Position_Selected.png', ...
    'Closed_Loop_Responses_Selected.png'};

for j = 1:length(figure_handles)

    try

        Maglev_export_figure(figure_handles(j),figure_names{j});

        % Export helper reports any failed export.

    catch ME

        warning('Could not save %s: %s', ...
            figure_names{j},ME.message);

    end

end
