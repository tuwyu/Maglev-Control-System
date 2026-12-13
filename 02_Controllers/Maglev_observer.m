%% MAGLEV SYSTEM - Full-Order State Observer

%% Load Integral Controller

if ~isappdata(0,'Maglev_ActiveRun')
    Maglev_integral;
end

%% Observability Verification

Ob = obsv(A,C);

rank_Ob = rank(Ob);
n_states = size(A,1);

disp('Observability Rank:');
disp(rank_Ob);

if rank_Ob == n_states
    disp('The system is completely observable.');
else
    error('The system is not completely observable.');
end

%% Observer Design Specifications

observer_speed_factors = [3 4 5];

dominant_controller_real = real(p1);

%% Desired Observer Pole Calculation

observer_poles = observer_speed_factors * ...
    dominant_controller_real;

disp('Desired Observer Poles:');
disp(observer_poles);

%% Estimated Observer Settling Time

Ts_observer_design = 4 / ...
    abs(max(real(observer_poles)));

fprintf('Estimated Observer Settling Time: %.4f s\n', ...
    Ts_observer_design);

%% Observer Gain Calculation

L = place(A',C',observer_poles)';

disp('Observer Gain (L):');
disp(L);

%% Observer Error Dynamics

A_observer = A - L*C;

actual_observer_poles = eig(A_observer);

disp('Actual Observer Poles:');
disp(actual_observer_poles);

%% Observer Stability Verification

stable_observer = all(real(actual_observer_poles) < 0);

if stable_observer
    disp('The observer error dynamics are stable.');
else
    error('The observer error dynamics are unstable.');
end

%% Measurement Noise Parameters

noise_mean = 0;

% Standard deviation: 0.01 mm
noise_std = 1e-5;

noise_sample_time = 0.001;

noise_seed = 42;

%% Noisy Measurement Simulation

rng(noise_seed,'twister');

t_obs = t_integral;

measurement_noise = noise_mean + ...
    noise_std*randn(size(t_obs));

% Actual position + sensor measurement noise
y_measured = xe + y_integral + measurement_noise;

%% Observer State-Space Model

A_obs = A - L*C;

B_obs = [B L];

C_obs = eye(3);

D_obs = zeros(3,2);

sys_observer = ss(A_obs,B_obs,C_obs,D_obs);

%% Observer Inputs

% Input 1: Control voltage deviation
% Input 2: Noisy position measurement deviation

U_observer = [delta_u_integral, y_measured-xe];

%% Initial Observer State

% Initial position estimation error: 0.1 mm

dxhat0 = [0.0001;
          0;
          0];

%% Observer Simulation

[X_estimated,~,~] = lsim( ...
    sys_observer,U_observer,t_obs,dxhat0,'zoh');

%% Actual and Estimated Physical States

X_actual = X_integral(:,1:3) + Xe(:)';

X_estimated = X_estimated + Xe(:)';

%% Estimation Error

estimation_error = X_actual - X_estimated;

%% Estimation Performance

% Root Mean Square Error

RMSE_position = sqrt(mean(estimation_error(:,1).^2))*1000;

RMSE_velocity = sqrt(mean(estimation_error(:,2).^2))*1000;

RMSE_current = sqrt(mean(estimation_error(:,3).^2));

%% Display Observer Results

fprintf('\n===== STATE OBSERVER RESULTS =====\n');

fprintf('Estimated Settling Time: %.4f s\n', ...
    Ts_observer_design);

fprintf('Sensor Noise Standard Deviation: %.4f mm\n', ...
    noise_std*1000);

fprintf('Position RMSE: %.6f mm\n', ...
    RMSE_position);

fprintf('Velocity RMSE: %.6f mm/s\n', ...
    RMSE_velocity);

fprintf('Current RMSE: %.6f A\n', ...
    RMSE_current);

%% Plot Appearance

blue = [0.10 0.35 0.80];

red = [0.82 0.20 0.20];

gray = [0.65 0.65 0.65];

%% Observer Comparison Figure

fig_observer = figure( ...
    'Color','w', ...
    'Name','Full-Order State Observer', ...
    'Position',[100 100 1150 850]);

layout_observer = tiledlayout(fig_observer,3,1, ...
    'TileSpacing','compact', ...
    'Padding','compact');

%% Position Estimation

ax_obs1 = nexttile(layout_observer);

hold on;

plot(t_obs,y_measured*1000, ...
    'Color',gray,'LineWidth',0.8);

plot(t_obs,X_actual(:,1)*1000, ...
    'Color',blue,'LineWidth',2.2);

plot(t_obs,X_estimated(:,1)*1000, ...
    'Color',red,'LineWidth',1.4);

title('Ball Position Estimation');

subtitle(sprintf('Position RMSE: %.5f mm', ...
    RMSE_position));

xlabel('Time (s)');
ylabel('Position (mm)');

legend('Noisy Measurement', ...
    'Actual Position', ...
    'Estimated Position', ...
    'Location','best');

grid on;
box on;
hold off;

%% Velocity Estimation

ax_obs2 = nexttile(layout_observer);

hold on;

plot(t_obs,X_actual(:,2)*1000, ...
    'Color',blue,'LineWidth',2.2);

plot(t_obs,X_estimated(:,2)*1000, ...
    'Color',red,'LineWidth',1.4);

title('Ball Velocity Estimation');

subtitle(sprintf('Velocity RMSE: %.5f mm/s', ...
    RMSE_velocity));

xlabel('Time (s)');
ylabel('Velocity (mm/s)');

legend('Actual Velocity', ...
    'Estimated Velocity', ...
    'Location','best');

grid on;
box on;
hold off;

%% Coil Current Estimation

ax_obs3 = nexttile(layout_observer);

hold on;

plot(t_obs,X_actual(:,3), ...
    'Color',blue,'LineWidth',2.2);

plot(t_obs,X_estimated(:,3), ...
    'Color',red,'LineWidth',1.4);

title('Coil Current Estimation');

subtitle(sprintf('Current RMSE: %.5f A', ...
    RMSE_current));

xlabel('Time (s)');
ylabel('Current (A)');

legend('Actual Current', ...
    'Estimated Current', ...
    'Location','best');

grid on;
box on;
hold off;

%% General Figure Settings

linkaxes([ax_obs1 ax_obs2 ax_obs3],'x');

xlim(ax_obs1,[t_obs(1) t_obs(end)]);

set([ax_obs1 ax_obs2 ax_obs3], ...
    'FontSize',11, ...
    'FontName','Arial');

title(layout_observer, ...
    'Maglev System - Full-Order State Observer Under Measurement Noise', ...
    'FontSize',15, ...
    'FontWeight','bold');

Maglev_export_figure(fig_observer,'Observer_Estimation.png');
