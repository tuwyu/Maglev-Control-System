%% MAGLEV SYSTEM - LQR with Integral Action (LQI)

%% 1. Load Linearized Model

if ~isappdata(0,'Maglev_ActiveRun')
    Maglev_linearization;
end

%% 2. Performance Requirements

Ts_desired = 0.30;
Mp_desired = 0.10;
ess_max = 0.00001;

reference_step = 0.0005;

Vmax = 24;

%% 3. Augmented State-Space Model

A_aug = [A zeros(3,1);
        -C 0];

B_aug = [B; 0];

C_aug = [C 0];

D_aug = 0;

Br_aug = [zeros(3,1); 1];

disp('Augmented A Matrix:');
disp(A_aug);

disp('Augmented B Matrix:');
disp(B_aug);

%% 4. Augmented Controllability Verification

Co_aug = ctrb(A_aug,B_aug);

rank_Co_aug = rank(Co_aug);

disp('Augmented Controllability Rank:');
disp(rank_Co_aug);

if rank_Co_aug == size(A_aug,1)
    disp('The augmented system is completely controllable.');
else
    error('The augmented system is not completely controllable.');
end

%% 5. LQR Design Specifications - Bryson's Rule

% Characteristic state and input scales

x_scale = 0.0005;       % Position [m]
v_scale = 0.005;        % Velocity [m/s]
i_scale = 0.1;          % Current [A]
xi_scale = 0.00001;     % Integral error [m*s]
u_scale = 1;            % Voltage deviation [V]

%% 6. State Weight Calculation

% Bryson's Rule: qj = 1 / scale_j^2

qx = 1/x_scale^2;

qv = 1/v_scale^2;

qi = 1/i_scale^2;

qxi = 1/xi_scale^2;

fprintf('\n===== STATE WEIGHTS =====\n');

fprintf('Position weight: %.6e\n',qx);

fprintf('Velocity weight: %.6e\n',qv);

fprintf('Current weight: %.6e\n',qi);

fprintf('Integral error weight: %.6e\n',qxi);

%% 7. Q and R Matrices

Q_lqr = diag([qx qv qi qxi]);

R_lqr = 1/u_scale^2;

disp('LQR Weighting Matrix Q:');
disp(Q_lqr);

disp('LQR Weighting Matrix R:');
disp(R_lqr);

%% 8. Weighting Matrix Verification

eigenvalues_Q = eig(Q_lqr);

if all(eigenvalues_Q > 0) && R_lqr > 0

    disp('Q and R are positive definite.');

else

    error('Invalid LQR weighting matrices.');

end

%% 9. Algebraic Riccati Equation Solution

% Continuous-time Algebraic Riccati Equation:
%
% A_aug'*P + P*A_aug
% - P*B_aug*inv(R)*B_aug'*P + Q = 0
%
% MATLAB solves the Riccati equation numerically.

[K_lqr_aug,P_lqr,poles_lqr] = ...
    lqr(A_aug,B_aug,Q_lqr,R_lqr);

fprintf('\n===== RICCATI EQUATION SOLUTION =====\n');

disp('Riccati Solution Matrix P:');

format short e;
disp(P_lqr);
format short e;

%% 10. Symmetry Verification of P

P_symmetry_error = norm(P_lqr-P_lqr','fro') / ...
    norm(P_lqr,'fro');

fprintf('Relative P Symmetry Error: %.6e\n', ...
    P_symmetry_error);

%% 11. Positive Definiteness of P

eigenvalues_P = eig((P_lqr+P_lqr')/2);

disp('Eigenvalues of P:');
disp(eigenvalues_P);

positive_P = all(eigenvalues_P > 0);

if positive_P

    disp('The Riccati solution P is positive definite.');

else

    warning('P is not positive definite.');

end

%% 12. Mathematical Optimal Gain Calculation

% Optimal gain:
%
% K = inv(R)*B_aug'*P

K_lqr_calculated = R_lqr \ (B_aug'*P_lqr);

disp('Mathematically Calculated LQR Gain:');
disp(K_lqr_calculated);

disp('MATLAB LQR Gain:');
disp(K_lqr_aug);

%% 13. Optimal Gain Verification

gain_difference = norm( ...
    K_lqr_aug-K_lqr_calculated);

fprintf('Gain Difference: %.10e\n', ...
    gain_difference);

%% 14. State Feedback and Integral Gain Separation

Kx_lqr = K_lqr_aug(1:3);

Ki_lqr = K_lqr_aug(4);

disp('LQR State Feedback Gain (Kx_lqr):');
disp(Kx_lqr);

disp('LQR Integral Gain (Ki_lqr):');
disp(Ki_lqr);

%% 15. Algebraic Riccati Equation Verification

% Verify that the calculated P satisfies the ARE.

ARE_term1 = A_aug'*P_lqr;

ARE_term2 = P_lqr*A_aug;

ARE_term3 = P_lqr*B_aug* ...
    (R_lqr\(B_aug'*P_lqr));

ARE_term4 = Q_lqr;

ARE_residual = ARE_term1 + ARE_term2 ...
    - ARE_term3 + ARE_term4;

disp('Riccati Equation Residual Matrix:');
disp(ARE_residual);

relative_ARE_residual = ...
    norm(ARE_residual,'fro') / norm(Q_lqr,'fro');

fprintf('Relative Riccati Residual: %.6e\n', ...
    relative_ARE_residual);

if relative_ARE_residual < 1e-6

    disp('The Algebraic Riccati Equation is satisfied numerically.');

else

    warning('The Riccati residual exceeds the selected tolerance.');

end

%% 16. Closed-Loop State-Space Model

Acl_lqr = A_aug-B_aug*K_lqr_aug;

disp('LQR Closed-Loop A Matrix:');
disp(Acl_lqr);

%% 17. Closed-Loop Pole Analysis

closed_loop_poles_lqr = eig(Acl_lqr);

disp('LQR Closed-Loop Poles:');
format short g;
disp(closed_loop_poles_lqr);

stable_lqr = all(real(closed_loop_poles_lqr)<0);

if stable_lqr

    disp('The LQR closed-loop system is stable.');

else

    error('The LQR closed-loop system is unstable.');

end

%% 18. Reference Tracking Simulation

sys_lqr = ss(Acl_lqr,Br_aug,C_aug,D_aug);

t_lqr = (0:0.001:1)';

dx0_lqr = zeros(4,1);

r_lqr = reference_step*ones(size(t_lqr));

[y_lqr,t_lqr,X_lqr] = ...
    lsim(sys_lqr,r_lqr,t_lqr,dx0_lqr);

%% 19. Physical State Calculations

position_lqr = (xe+y_lqr)*1000;

reference_lqr = (xe+r_lqr)*1000;

velocity_lqr = ve+X_lqr(:,2);

current_lqr = ie+X_lqr(:,3);

integral_error_lqr = X_lqr(:,4);

%% 20. Control Voltage Calculation

% Delta u = -K*z
% V = Ve + Delta u

delta_u_lqr = -X_lqr*K_lqr_aug';

voltage_lqr = Ve+delta_u_lqr;

%% 21. Tracking Error

error_lqr = r_lqr-y_lqr;

tolerance_lqr = 0.02*abs(reference_step);

%% 22. Settling Time Calculation

last_outside_lqr = find( ...
    abs(error_lqr)>tolerance_lqr, ...
    1,'last');

if isempty(last_outside_lqr)

    Ts_lqr = 0;

elseif last_outside_lqr == length(t_lqr)

    Ts_lqr = NaN;

else

    Ts_lqr = t_lqr(last_outside_lqr+1);

end

%% 23. Maximum Overshoot Calculation

Mp_lqr = max(0,max( ...
    sign(reference_step)*(y_lqr-r_lqr))) ...
    /abs(reference_step)*100;

%% 24. Final Tracking Error

ess_lqr = abs(error_lqr(end))*1000;

%% 25. Maximum Physical Values

position_peak_lqr = max(position_lqr);

velocity_peak_lqr = max(abs(velocity_lqr));

I_peak_lqr = max(abs(current_lqr));

V_peak_lqr = max(abs(voltage_lqr));

%% 26. Performance Requirements Verification

requirements_met_lqr = ...
    stable_lqr && ...
    Ts_lqr <= Ts_desired && ...
    Mp_lqr <= Mp_desired*100 && ...
    ess_lqr <= ess_max*1000 && ...
    I_peak_lqr <= Imax && ...
    V_peak_lqr <= Vmax;

%% 27. Display Performance Results

fprintf('\n===== LQR CONTROLLER RESULTS =====\n');

fprintf('Settling Time: %.4f s\n',Ts_lqr);

fprintf('Maximum Overshoot: %.4f %%\n',Mp_lqr);

fprintf('Final Tracking Error: %.9f mm\n',ess_lqr);

fprintf('Maximum Position: %.4f mm\n', ...
    position_peak_lqr);

fprintf('Maximum Velocity: %.6f mm/s\n', ...
    velocity_peak_lqr*1000);

fprintf('Maximum Current: %.4f A\n',I_peak_lqr);

fprintf('Maximum Voltage: %.4f V\n',V_peak_lqr);

fprintf('Integral Gain: %.6f\n',Ki_lqr);

if requirements_met_lqr

    disp('All performance requirements are satisfied.');

else

    disp('Some performance requirements are not satisfied.');

end

%% 28. Plot Appearance

blue = [0.10 0.35 0.80];

red = [0.82 0.20 0.20];

green = [0.12 0.55 0.35];

%% 29. LQR System Response Figure

fig_lqr = figure( ...
    'Color','w', ...
    'Name','LQR Controller Responses', ...
    'Position',[100 100 1250 800]);

layout_lqr = tiledlayout(fig_lqr,2,2, ...
    'TileSpacing','compact', ...
    'Padding','compact');

%% Ball Position

ax_lqr1 = nexttile(layout_lqr);

hold on;

plot(t_lqr,position_lqr, ...
    'Color',blue,'LineWidth',2);

yline((xe+reference_step)*1000, ...
    '--k','Reference');

yline((xe+reference_step+tolerance_lqr)*1000, ...
    ':','Color',green,'HandleVisibility','off');

yline((xe+reference_step-tolerance_lqr)*1000, ...
    ':','Color',green,'HandleVisibility','off');

xline(Ts_desired,'--', ...
    'Color',red,'HandleVisibility','off');

title('Ball Position');

subtitle(sprintf('Ts = %.3f s | Mp = %.2f %%', ...
    Ts_lqr,Mp_lqr));

xlabel('Time (s)');
ylabel('Position (mm)');

grid on;
box on;
hold off;

%% Ball Velocity

ax_lqr2 = nexttile(layout_lqr);

plot(t_lqr,velocity_lqr*1000, ...
    'Color',blue,'LineWidth',2);

title('Ball Velocity');

subtitle(sprintf('Peak: %.4f mm/s', ...
    velocity_peak_lqr*1000));

xlabel('Time (s)');
ylabel('Velocity (mm/s)');

grid on;
box on;

%% Coil Current

ax_lqr3 = nexttile(layout_lqr);

plot(t_lqr,current_lqr, ...
    'Color',blue,'LineWidth',2);

yline(ie,'--k','Initial Equilibrium');

title('Coil Current');

subtitle(sprintf('Peak: %.4f A | Limit: %.1f A', ...
    I_peak_lqr,Imax));

xlabel('Time (s)');
ylabel('Current (A)');

grid on;
box on;

%% Control Voltage

ax_lqr4 = nexttile(layout_lqr);

plot(t_lqr,voltage_lqr, ...
    'Color',blue,'LineWidth',2);

yline(Ve,'--k','Initial Equilibrium');

title('Control Voltage');

subtitle(sprintf('Peak: %.4f V | Limit: %.0f V', ...
    V_peak_lqr,Vmax));

xlabel('Time (s)');
ylabel('Voltage (V)');

grid on;
box on;

%% 30. General Figure Settings

linkaxes([ax_lqr1 ax_lqr2 ax_lqr3 ax_lqr4],'x');

xlim(ax_lqr1,[0 1]);

set([ax_lqr1 ax_lqr2 ax_lqr3 ax_lqr4], ...
    'FontSize',11, ...
    'FontName','Arial');

title(layout_lqr, ...
    'Maglev System - LQR with Integral Action', ...
    'FontSize',15, ...
    'FontWeight','bold');

Maglev_export_figure(fig_lqr,'LQI_System_Responses.png');
