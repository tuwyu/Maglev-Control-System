%% MAGLEV SYSTEM - State Feedback with Integral Action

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

%% Augmented State-Space Model

A_aug = [A zeros(3,1);
        -C 0];

B_aug = [B; 0];
C_aug = [C 0];
D_aug = 0;

% Reference input matrix
Br_aug = [zeros(3,1); 1];

disp('Augmented A Matrix:');
disp(A_aug);

disp('Augmented B Matrix:');
disp(B_aug);

disp('Augmented C Matrix:');
disp(C_aug);

%% Augmented Controllability Analysis

Co_aug = ctrb(A_aug,B_aug);
rank_Co_aug = rank(Co_aug);
n_aug = size(A_aug,1);

disp('Augmented Controllability Rank:');
disp(rank_Co_aug);

disp('Number of Augmented States:');
disp(n_aug);

if rank_Co_aug == n_aug
    disp('The augmented system is completely controllable.');
else
    error('The augmented system is not completely controllable.');
end

%% Selected Pole Design Specifications

Ts_design = 0.25;
Mp_design = 0.05;

pole_factor = 7;
integral_pole_factor = 3;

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
p4 = integral_pole_factor * real(p1);

desired_poles_aug = [p1 p2 p3 p4];

disp('Desired Augmented Closed-Loop Poles:');
disp(desired_poles_aug);

%% Augmented State Feedback Gain Calculation

K_aug = place(A_aug,B_aug,desired_poles_aug);

disp('Augmented State Feedback Gain:');
disp(K_aug);

%% State Feedback and Integral Gain Separation

Kx = K_aug(1:3);
Ki = K_aug(4);

disp('State Feedback Gain (Kx):');
disp(Kx);

disp('Integral Gain (Ki):');
disp(Ki);

%% Augmented Closed-Loop Stability Verification

Acl_aug = A_aug - B_aug*K_aug;

closed_loop_poles_aug = eig(Acl_aug);
open_loop_poles_aug = eig(A_aug);

disp('Actual Augmented Closed-Loop Poles:');
disp(closed_loop_poles_aug);

stable_aug = all(real(closed_loop_poles_aug) < 0);

if stable_aug
    disp('The augmented closed-loop system is stable.');
else
    disp('The augmented closed-loop system is unstable.');
end

%% Reference Tracking Simulation

% Closed-loop system with reference input
sys_integral = ss(Acl_aug,Br_aug,C_aug,D_aug);

% Simulation time
t_integral = (0:0.001:1)';

% Initial state deviations
dx0_aug = [0; 0; 0; 0];

% Reference input (0.5 mm)
r_integral = reference_step * ones(size(t_integral));

% Reference tracking simulation
[y_integral,t_integral,X_integral] = ...
    lsim(sys_integral,r_integral,t_integral,dx0_aug);

% Actual ball position [mm]
position_integral = (xe + y_integral)*1000;

% Actual reference position [mm]
reference_integral = (xe + r_integral)*1000;

%% Physical State Calculations

velocity_integral = ve + X_integral(:,2);
current_integral = ie + X_integral(:,3);
integral_error = X_integral(:,4);

%% Control Voltage Calculation

delta_u_integral = -X_integral*K_aug';
voltage_integral = Ve + delta_u_integral;

%% Numerical Performance Analysis

% Tracking error [m]
tracking_error = r_integral - y_integral;

% Settling tolerance: 2% of reference step
tolerance_integral = 0.02 * abs(reference_step);

% Settling time
last_outside = find( ...
    abs(tracking_error) > tolerance_integral, ...
    1,'last');

if isempty(last_outside)
    Ts_integral = 0;

elseif last_outside == length(t_integral)
    Ts_integral = NaN;

else
    Ts_integral = t_integral(last_outside + 1);
end

% Maximum overshoot [%]
Mp_integral = max(0, ...
    max(sign(reference_step) * ...
    (y_integral-r_integral))) ...
    / abs(reference_step)*100;

% Final tracking error [mm]
ess_integral = abs(tracking_error(end))*1000;

% Maximum velocity, current and voltage
velocity_peak_integral = max(abs(velocity_integral));
I_peak_integral = max(abs(current_integral));
V_peak_integral = max(abs(voltage_integral));

% Maximum ball position
position_peak_integral = max(position_integral);

%% Performance Requirements Verification

requirements_met_integral = ...
    stable_aug && ...
    Ts_integral <= Ts_desired && ...
    Mp_integral <= Mp_desired*100 && ...
    ess_integral <= ess_max*1000 && ...
    I_peak_integral <= Imax && ...
    V_peak_integral <= Vmax;

%% Display Performance Results

fprintf('\n===== INTEGRAL CONTROLLER RESULTS =====\n');

fprintf('Settling Time: %.4f s\n',Ts_integral);
fprintf('Maximum Overshoot: %.4f %%\n',Mp_integral);
fprintf('Final Tracking Error: %.9f mm\n',ess_integral);

fprintf('Maximum Position: %.4f mm\n', ...
    position_peak_integral);

fprintf('Maximum Velocity: %.6f m/s\n', ...
    velocity_peak_integral);

fprintf('Maximum Current: %.4f A\n',I_peak_integral);
fprintf('Maximum Voltage: %.4f V\n',V_peak_integral);
fprintf('Integral Gain: %.4f\n',Ki);

if requirements_met_integral
    disp('All performance requirements are satisfied.');
else
    disp('Some performance requirements are not satisfied.');
end

%% Plot Appearance Settings

% true  = display figures after saving
% false = save figures without displaying them

show_integral_figures = isappdata(0,'Maglev_ShowFigures') && getappdata(0,'Maglev_ShowFigures');

blue = [0.10 0.35 0.80];
red = [0.82 0.20 0.20];
green = [0.12 0.55 0.35];

%% FIGURE 1 - Augmented Pole Distribution

fig_poles = figure('Color','w','Visible','off', ...
    'Name','Augmented Pole Distribution', ...
    'Position',[100 100 1050 600]);

ax_poles = axes(fig_poles);

hold(ax_poles,'on');

% Automatic axis limits
all_poles_aug = [open_loop_poles_aug;
                 closed_loop_poles_aug];

xmin = 10*floor( ...
    (min([real(all_poles_aug);0])-10)/10);

xmax = 10*ceil( ...
    (max([real(all_poles_aug);0])+10)/10);

ymax = max(30,10*ceil( ...
    (max(abs(imag(all_poles_aug)))+5)/10));

% Stable region
patch(ax_poles,[xmin 0 0 xmin], ...
    [-ymax -ymax ymax ymax], ...
    [0.90 0.96 0.92], ...
    'EdgeColor','none', ...
    'HandleVisibility','off');

% Unstable region
patch(ax_poles,[0 xmax xmax 0], ...
    [-ymax -ymax ymax ymax], ...
    [1.00 0.92 0.92], ...
    'EdgeColor','none', ...
    'HandleVisibility','off');

xline(ax_poles,0,'--k','HandleVisibility','off');
yline(ax_poles,0,'--k','HandleVisibility','off');

% Augmented open-loop poles
h_open = plot(ax_poles, ...
    real(open_loop_poles_aug), ...
    imag(open_loop_poles_aug),'o', ...
    'Color',red, ...
    'MarkerSize',9,'LineWidth',2);

% Augmented closed-loop poles
h_closed = plot(ax_poles, ...
    real(closed_loop_poles_aug), ...
    imag(closed_loop_poles_aug),'x', ...
    'Color',blue, ...
    'MarkerSize',12,'LineWidth',2.5);

% Closed-loop pole labels
for j = 1:length(closed_loop_poles_aug)

    p = closed_loop_poles_aug(j);

    if abs(imag(p)) < 1e-6
        pole_label = sprintf('%.2f',real(p));
    else
        pole_label = sprintf('%.2f %+.2fj', ...
            real(p),imag(p));
    end

    text(ax_poles,real(p),imag(p)+2, ...
        pole_label, ...
        'HorizontalAlignment','center', ...
        'FontSize',10, ...
        'FontWeight','bold', ...
        'Color',blue);
end

% Integrator pole label
text(ax_poles,0,-3,'Integrator Pole', ...
    'HorizontalAlignment','center', ...
    'FontSize',10,'Color',red);

% Region labels
text(ax_poles,xmin/2,ymax-2, ...
    'STABLE REGION', ...
    'HorizontalAlignment','center', ...
    'FontWeight','bold','Color',green);

text(ax_poles,xmax/2,ymax-2, ...
    'UNSTABLE REGION', ...
    'HorizontalAlignment','center', ...
    'FontWeight','bold','Color',red);

xlabel(ax_poles,'Real Axis (s^{-1})');
ylabel(ax_poles,'Imaginary Axis (s^{-1})');

title(ax_poles, ...
    'Augmented Open-Loop vs Closed-Loop Poles');

subtitle(ax_poles,sprintf( ...
    'Maglev System | Integral Pole Factor = %d', ...
    integral_pole_factor));

legend(ax_poles,[h_open h_closed], ...
    {'Augmented Open-Loop Poles', ...
     'Augmented Closed-Loop Poles'}, ...
    'Location','southwest');

xlim(ax_poles,[xmin xmax]);
ylim(ax_poles,[-ymax ymax]);

set(ax_poles,'FontSize',12,'FontName','Arial');

grid(ax_poles,'on');
box(ax_poles,'on');
hold(ax_poles,'off');

%% FIGURE 2 - Detailed Reference Tracking

% Reference and tolerance limits [mm]
ref_mm = (xe + reference_step)*1000;

lower_tol = ref_mm - tolerance_integral*1000;
upper_tol = ref_mm + tolerance_integral*1000;

fig_position = figure('Color','w','Visible','off', ...
    'Name','Integral Reference Tracking', ...
    'Position',[100 100 1350 600]);

layout_position = tiledlayout(fig_position,1,2, ...
    'TileSpacing','compact', ...
    'Padding','compact');

% Zoom interval
if isnan(Ts_integral)
    zoom_center = Ts_desired;
else
    zoom_center = Ts_integral;
end

zoom_start = max(t_integral(1),zoom_center-0.08);
zoom_end = min(t_integral(end),zoom_center+0.15);

for panel = 1:2

    ax = nexttile(layout_position);

    hold(ax,'on');

    % Settling tolerance band
    h_band = patch(ax, ...
        [t_integral(1) t_integral(end) ...
         t_integral(end) t_integral(1)], ...
        [lower_tol lower_tol upper_tol upper_tol], ...
        green,'FaceAlpha',0.15, ...
        'EdgeColor','none');

    % Ball position
    h_position = plot(ax, ...
        t_integral,position_integral, ...
        'Color',blue,'LineWidth',2.3);

    % Reference position
    h_reference = yline(ax,ref_mm, ...
        '--k','LineWidth',1.3);

    % Tolerance boundaries
    yline(ax,lower_tol,':', ...
        'Color',green, ...
        'HandleVisibility','off');

    yline(ax,upper_tol,':', ...
        'Color',green, ...
        'HandleVisibility','off');

    % Desired settling time
    h_desired = xline(ax,Ts_desired,'--', ...
        'Color',red,'LineWidth',1.5);

    % Actual settling time
    if ~isnan(Ts_integral)

        h_actual = xline(ax,Ts_integral,'-.', ...
            'Color',green,'LineWidth',1.8);

        idx_settle = find( ...
            t_integral >= Ts_integral,1);

        plot(ax,t_integral(idx_settle), ...
            position_integral(idx_settle),'o', ...
            'MarkerFaceColor',green, ...
            'MarkerEdgeColor',green, ...
            'MarkerSize',7, ...
            'HandleVisibility','off');
    end

    xlabel(ax,'Time (s)');
    ylabel(ax,'Ball Position (mm)');

    if panel == 1

        % Full reference tracking response
        title(ax,'Full Reference Tracking Response');

        subtitle(ax,sprintf( ...
            'Ts = %.3f s | Mp = %.2f %%', ...
            Ts_integral,Mp_integral));

        xlim(ax,[t_integral(1) t_integral(end)]);

        if ~isnan(Ts_integral)

            legend(ax, ...
                [h_position h_reference h_band ...
                 h_desired h_actual], ...
                {'Ball Position', ...
                 'Reference', ...
                 '2% Tolerance Band', ...
                 'Target Settling Time', ...
                 'Actual Settling Time'}, ...
                'Location','southeast');

        else

            legend(ax, ...
                [h_position h_reference ...
                 h_band h_desired], ...
                {'Ball Position', ...
                 'Reference', ...
                 '2% Tolerance Band', ...
                 'Target Settling Time'}, ...
                'Location','southeast');
        end

    else

        % Zoomed settling region
        title(ax,'Settling Region - Zoomed');

        subtitle(ax,sprintf( ...
            'Tolerance Band: %.3f - %.3f mm', ...
            lower_tol,upper_tol));

        xlim(ax,[zoom_start zoom_end]);

        % Automatic zoom limits
        zoom_idx = t_integral >= zoom_start & ...
                   t_integral <= zoom_end;

        zoom_values = [position_integral(zoom_idx);
                       lower_tol;
                       upper_tol];

        zoom_min = min(zoom_values);
        zoom_max = max(zoom_values);

        zoom_padding = max(0.001, ...
            0.15*(zoom_max-zoom_min));

        ylim(ax,[zoom_min-zoom_padding ...
                 zoom_max+zoom_padding]);

        if ~isnan(Ts_integral)

            xline(ax,Ts_integral,'-.', ...
                sprintf('Actual: %.3f s',Ts_integral), ...
                'Color',green, ...
                'LabelVerticalAlignment','bottom', ...
                'HandleVisibility','off');
        end

        xline(ax,Ts_desired,'--', ...
            sprintf('Target: %.3f s',Ts_desired), ...
            'Color',red, ...
            'LabelVerticalAlignment','top', ...
            'HandleVisibility','off');
    end

    set(ax,'FontSize',11,'FontName','Arial');

    grid(ax,'on');
    box(ax,'on');
    hold(ax,'off');
end

title(layout_position, ...
    'Maglev System - Integral State Feedback', ...
    'FontSize',15,'FontWeight','bold');

%% FIGURE 3 - Detailed System Responses

fig_responses = figure('Color','w','Visible','off', ...
    'Name','Integral Controller Responses', ...
    'Position',[100 100 1200 850]);

layout_responses = tiledlayout(fig_responses,2,2, ...
    'TileSpacing','compact', ...
    'Padding','compact');

%% Velocity Response

ax_v = nexttile(layout_responses);

plot(ax_v,t_integral,velocity_integral*1000, ...
    'Color',blue,'LineWidth',2.2);

yline(ax_v,ve*1000,'--k');

title(ax_v,'Velocity Response');

subtitle(ax_v,sprintf( ...
    'Peak Absolute Velocity: %.4f mm/s', ...
    velocity_peak_integral*1000));

xlabel(ax_v,'Time (s)');
ylabel(ax_v,'Velocity (mm/s)');

grid(ax_v,'on');
box(ax_v,'on');

%% Coil Current Response

ax_i = nexttile(layout_responses);

plot(ax_i,t_integral,current_integral, ...
    'Color',blue,'LineWidth',2.2);

yline(ax_i,ie,'--k','Initial Equilibrium');

title(ax_i,'Coil Current Response');

subtitle(ax_i,sprintf( ...
    'Peak: %.4f A | Limit: %.1f A', ...
    I_peak_integral,Imax));

xlabel(ax_i,'Time (s)');
ylabel(ax_i,'Current (A)');

% Automatic current axis limits
I_min_plot = min([current_integral;ie]);
I_max_plot = max([current_integral;ie]);

I_padding = max(0.002, ...
    0.15*(I_max_plot-I_min_plot));

ylim(ax_i,[I_min_plot-I_padding ...
           I_max_plot+I_padding]);

grid(ax_i,'on');
box(ax_i,'on');

%% Control Voltage Response

ax_u = nexttile(layout_responses);

plot(ax_u,t_integral,voltage_integral, ...
    'Color',blue,'LineWidth',2.2);

yline(ax_u,Ve,'--k','Initial Equilibrium');

title(ax_u,'Control Voltage Response');

subtitle(ax_u,sprintf( ...
    'Peak: %.4f V | Assumed Limit: +/- %.0f V', ...
    V_peak_integral,Vmax));

xlabel(ax_u,'Time (s)');
ylabel(ax_u,'Voltage (V)');

% Automatic voltage axis limits
V_min_plot = min([voltage_integral;Ve]);
V_max_plot = max([voltage_integral;Ve]);

V_padding = max(0.1, ...
    0.15*(V_max_plot-V_min_plot));

ylim(ax_u,[V_min_plot-V_padding ...
           V_max_plot+V_padding]);

grid(ax_u,'on');
box(ax_u,'on');

%% Integral Error Response

ax_int = nexttile(layout_responses);

plot(ax_int,t_integral,integral_error*1000, ...
    'Color',green,'LineWidth',2.2);

yline(ax_int,0,'--k');

title(ax_int,'Integral Error Response');

subtitle(ax_int, ...
    'Accumulated Position Tracking Error');

xlabel(ax_int,'Time (s)');
ylabel(ax_int,'Integral Error (mm s)');

grid(ax_int,'on');
box(ax_int,'on');

%% General Figure Settings

linkaxes([ax_v ax_i ax_u ax_int],'x');

xlim(ax_v,[t_integral(1) t_integral(end)]);

set([ax_v ax_i ax_u ax_int], ...
    'FontSize',11,'FontName','Arial');

title(layout_responses, ...
    'Maglev System - Integral Controller Responses', ...
    'FontSize',15,'FontWeight','bold');

%% FIGURE 4 - Position Tracking Error

fig_error = figure('Color','w','Visible','off', ...
    'Name','Position Tracking Error', ...
    'Position',[100 100 1000 550]);

ax_error = axes(fig_error);

hold(ax_error,'on');

% Tracking error tolerance band
patch(ax_error, ...
    [t_integral(1) t_integral(end) ...
     t_integral(end) t_integral(1)], ...
    [-tolerance_integral -tolerance_integral ...
      tolerance_integral tolerance_integral]*1000, ...
    green,'FaceAlpha',0.15, ...
    'EdgeColor','none', ...
    'HandleVisibility','off');

% Tracking error [mm]
plot(ax_error,t_integral,tracking_error*1000, ...
    'Color',blue,'LineWidth',2.2);

yline(ax_error,0,'--k');

yline(ax_error,tolerance_integral*1000,':', ...
    'Color',green);

yline(ax_error,-tolerance_integral*1000,':', ...
    'Color',green);

if ~isnan(Ts_integral)

    xline(ax_error,Ts_integral,'-.', ...
        'Actual Settling Time', ...
        'Color',green,'LineWidth',1.5);
end

xline(ax_error,Ts_desired,'--', ...
    'Target Settling Time', ...
    'Color',red,'LineWidth',1.5);

xlabel(ax_error,'Time (s)');
ylabel(ax_error,'Position Error (mm)');

title(ax_error,'Position Tracking Error');

subtitle(ax_error,sprintf( ...
    'Final Tracking Error: %.9f mm', ...
    ess_integral));

set(ax_error,'FontSize',12,'FontName','Arial');

grid(ax_error,'on');
box(ax_error,'on');
hold(ax_error,'off');

%% Save All Figures

% Use print instead of exportgraphics.

figure_handles = [fig_poles ...
                  fig_position ...
                  fig_responses ...
                  fig_error];

figure_names = { ...
    'Integral_Pole_Comparison.png', ...
    'Integral_Reference_Tracking.png', ...
    'Integral_System_Responses.png', ...
    'Integral_Tracking_Error.png'};

export_success = false(1,numel(figure_handles));

for j = 1:numel(figure_handles)

    fh = figure_handles(j);

    % Check figure validity
    if ~isgraphics(fh,'figure')

        warning('Figure unavailable: %s', ...
            figure_names{j});

        continue;
    end

    try

        % Prepare figure for printing
        set(fh, ...
            'PaperPositionMode','auto', ...
            'InvertHardcopy','off');

        drawnow nocallbacks;

        % Save PNG at 300 DPI
        print(fh,Maglev_result_path(figure_names{j}),'-dpng','-r300');

        export_success(j) = true;

        fprintf('Saved: %s\n',figure_names{j});

    catch ME

        warning('PNG not saved (%s): %s', ...
            figure_names{j},ME.message);

        % Save editable FIG backup if PNG export fails
        if isgraphics(fh,'figure')

            try

                [~,base_name] = fileparts(figure_names{j});

                savefig(fh,Maglev_result_path([base_name '.fig']));

                fprintf('Backup saved: %s.fig\n', ...
                    base_name);

            catch backup_error

                warning('FIG backup failed: %s', ...
                    backup_error.message);
            end
        end
    end

    % Show or close figure after saving
    if isgraphics(fh,'figure')

        if show_integral_figures || ~export_success(j)
            set(fh,'Visible','on');
        else
            close(fh);
        end
    end
end

%% Export Status

if all(export_success)

    disp('All integral controller figures saved successfully.');

else

    disp('Controller calculations are complete; check figure export warnings.');

end
