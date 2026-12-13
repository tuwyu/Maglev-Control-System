%% MAGLEV SYSTEM - Integral Controller Parametric Study

%% Load Existing Integral Controller

if ~isappdata(0,'Maglev_ActiveRun')
    Maglev_integral;
end

%% Fourth Pole Factor Candidates

integral_pole_factors = [2 3 4 5 6 8];

%% Test Conditions

t_test = (0:0.001:1)';

dx0_test = zeros(4,1);

r_test = reference_step * ones(size(t_test));

tolerance_test = 0.02 * abs(reference_step);
%% Parametric Sweep

results_integral = zeros(length(integral_pole_factors),9);

for j = 1:length(integral_pole_factors)

    % Fourth pole selection
    factor = integral_pole_factors(j);

    p4_test = factor * real(p1);

    poles_test = [p1 p2 p3 p4_test];

    % Controller gain calculation
    K_aug_test = place(A_aug,B_aug,poles_test);

    % Closed-loop system
    Acl_aug_test = A_aug - B_aug*K_aug_test;

    sys_test = ss(Acl_aug_test,Br_aug,C_aug,D_aug);

    % Reference tracking simulation
    [y_test,t_out,X_test] = ...
        lsim(sys_test,r_test,t_test,dx0_test);

    % Physical state calculations
    current_test = ie + X_test(:,3);

    voltage_test = Ve - X_test*K_aug_test';

    % Tracking error
    error_test = r_test - y_test;

    % Settling time
    last_idx = find(abs(error_test) > tolerance_test, ...
        1,'last');

    if isempty(last_idx)

        Ts_test = 0;

    elseif last_idx == length(t_out)

        Ts_test = NaN;

    else

        Ts_test = t_out(last_idx+1);

    end

    % Maximum overshoot
    Mp_test = max(0,max(sign(reference_step) * ...
        (y_test-r_test))) / abs(reference_step)*100;

    % Final tracking error [mm]
    ess_test = abs(error_test(end))*1000;

    % Maximum current and voltage
    I_test = max(abs(current_test));

    V_test = max(abs(voltage_test));

    % Integral gain
    Ki_test = K_aug_test(4);

    % Stability verification
    stable_test = all(real(eig(Acl_aug_test)) < 0);

    % Store results
    results_integral(j,:) = ...
        [factor p4_test Ts_test Mp_test ...
         ess_test I_test V_test Ki_test stable_test];

end

%% Create Results Table

Integral_Results_Table = array2table( ...
    results_integral, ...
    'VariableNames',{ ...
    'Integral_Pole_Factor', ...
    'Fourth_Pole', ...
    'Settling_Time_s', ...
    'Overshoot_pct', ...
    'Final_Error_mm', ...
    'Peak_Current_A', ...
    'Peak_Voltage_V', ...
    'Integral_Gain', ...
    'Stable'});

%% Performance Requirements Verification

Integral_Results_Table.Requirements_Met = ...
    Integral_Results_Table.Settling_Time_s <= Ts_desired & ...
    Integral_Results_Table.Overshoot_pct <= Mp_desired*100 & ...
    Integral_Results_Table.Final_Error_mm <= ess_max*1000 & ...
    Integral_Results_Table.Peak_Current_A <= Imax & ...
    Integral_Results_Table.Peak_Voltage_V <= Vmax & ...
    Integral_Results_Table.Stable == 1;

disp('Integral Controller Parametric Study Results:');

disp(Integral_Results_Table);

%% Save Parametric Study Results

save(Maglev_result_path('Integral_Parametric_Results.mat'), ...
    'Integral_Results_Table');

writetable(Integral_Results_Table, ...
    Maglev_result_path('Integral_Parametric_Results.csv'));
