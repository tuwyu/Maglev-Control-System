%% MAGLEV SYSTEM - Disturbance Rejection

%% Load Integral Controller

if ~isappdata(0,'Maglev_ActiveRun')
    Maglev_integral;
end

%% Disturbance Input Matrix

Bd_aug = [0;
          1/m;
          0;
          0];

disp('Disturbance Input Matrix:');
disp(Bd_aug);

%% Closed-Loop System with Disturbance Input

B_dist = [Br_aug Bd_aug];

D_dist = zeros(1,2);

sys_dist = ss(Acl_aug,B_dist,C_aug,D_dist);

%% Simulation Time

t_dist = (0:0.001:1.5)';

%% Initial Conditions

dx0_dist = zeros(4,1);

%% Constant Reference

r_dist = zeros(size(t_dist));

%% Step Disturbance

disturbance_time = 0.5;

disturbance_force = 0.05*m*g;

F_dist = disturbance_force * ...
    double(t_dist >= disturbance_time);

%% Input Signals

U_dist = [r_dist F_dist];

%% Disturbance Rejection Simulation

[y_dist,t_dist,X_dist] = ...
    lsim(sys_dist,U_dist,t_dist,dx0_dist,'zoh');

%% Actual Ball Position

position_dist = (xe + y_dist)*1000;

%% Disturbance Rejection Position Plot

figure('Color','w', ...
    'Position',[100 100 1050 650]);

tiledlayout(2,1);

%% Applied Disturbance

nexttile;

stairs(t_dist,F_dist,'r','LineWidth',2);

title('Applied Disturbance Force');

ylabel('Force (N)');

grid on;
box on;

%% Ball Position Response

nexttile;

plot(t_dist,position_dist,'b','LineWidth',2);

hold on;

yline(xe*1000,'--k','Reference');

xline(disturbance_time,'--r', ...
    'Disturbance Applied');

title('Disturbance Rejection Response');

xlabel('Time (s)');
ylabel('Ball Position (mm)');

grid on;
box on;

hold off;

sgtitle('Maglev System - Disturbance Rejection');
Maglev_export_figure(gcf,'Disturbance_Response.png');

%% Comparison with Non-Integral State Feedback

% Load previously designed controller
if ~isappdata(0,'Maglev_ActiveRun')
    Maglev_poleplacement;
end

% Disturbance input matrix
Bd = [0; 1/m; 0];

% Closed-loop system without integral action
sys_dist_no_integral = ss(A-B*K,Bd,C,0);

% Disturbance response
[y_dist_no_integral,~,X_dist_no_integral] = ...
    lsim(sys_dist_no_integral,F_dist,t_dist, ...
    zeros(3,1),'zoh');

% Actual ball position [mm]
position_dist_no_integral = ...
    (xe+y_dist_no_integral)*1000;
%% Disturbance Rejection Comparison Plot

figure('Color','w', ...
    'Position',[100 100 1050 600]);

hold on;

h1 = plot(t_dist,position_dist_no_integral, ...
    'Color',[0.85 0.33 0.10], ...
    'LineWidth',2.2);

h2 = plot(t_dist,position_dist, ...
    'Color',[0.10 0.35 0.80], ...
    'LineWidth',2.2);

h3 = yline(xe*1000,'--k', ...
    'LineWidth',1.3);

h4 = xline(disturbance_time,'--r', ...
    'LineWidth',1.3);

xlabel('Time (s)');
ylabel('Ball Position (mm)');

title('Disturbance Rejection Comparison');

subtitle('State Feedback vs Integral State Feedback');

legend([h1 h2 h3 h4], ...
    {'Without Integral Action', ...
     'With Integral Action', ...
     'Reference', ...
     'Disturbance Applied'}, ...
    'Location','best');

set(gca,'FontSize',12,'FontName','Arial');

grid on;
box on;
hold off;

Maglev_export_figure(gcf,'Disturbance_Comparison.png');
