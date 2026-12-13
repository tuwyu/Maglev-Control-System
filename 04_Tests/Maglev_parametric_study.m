%% MAGLEV SYSTEM - Parametric Study

%% Load Linearized Model

if ~isappdata(0,'Maglev_ActiveRun')
    Maglev_linearization;
end

%% Performance Requirements

Ts_desired = 0.3;       % Maximum settling time [s]
Mp_desired = 0.10;      % Maximum overshoot
ess_max = 0.00001;      % Maximum steady-state error [m]
Vmax = 24;              % Assumed voltage limit [V]

%% Pole Design Specifications

Ts_design = 0.25;       % Design settling time [s]
Mp_design = 0.10;       % Design overshoot

%% Dominant Pole Calculation

zeta = -log(Mp_design) / sqrt(pi^2 + log(Mp_design)^2);

wn = 4 / (zeta * Ts_design);

p1 = -zeta*wn + 1i*wn*sqrt(1-zeta^2);
p2 = conj(p1);

%% Test Conditions

dx0 = [0.0001; 0; 0];

t = 0:0.001:1;

pole_factors = 2:30;

%% Parametric Sweep

results = zeros(length(pole_factors),8);

for j = 1:length(pole_factors)

    factor = pole_factors(j);

    % Third pole
    p3_test = factor * real(p1);

    % Controller design
    poles_test = [p1 p2 p3_test];

    K_test = place(A,B,poles_test);

    Acl_test = A - B*K_test;

    sys_test = ss(Acl_test,B,C,D);

    % Initial condition response
    [y_test,t_test,X_test] = initial(sys_test,dx0,t);

    % Current and voltage
    current_test = ie + X_test(:,3);

    voltage_test = Ve - X_test*K_test';

    % Settling time
    tolerance = 0.02 * abs(dx0(1));

    last_idx = find(abs(y_test) > tolerance,1,'last');

    if isempty(last_idx)
        Ts_test = 0;
    elseif last_idx == length(t_test)
        Ts_test = NaN;
    else
        Ts_test = t_test(last_idx+1);
    end

    % Overshoot [%]
    Mp_test = max(0,-min(sign(dx0(1))*y_test)) ...
        / abs(dx0(1))*100;

    % Final position error [mm]
    ess_test = abs(y_test(end))*1000;

    % Maximum current and voltage
    I_test = max(abs(current_test));
    V_test = max(abs(voltage_test));

    % Stability
    stable_test = all(real(eig(Acl_test)) < 0);

    % Store results
    results(j,:) = [factor p3_test Ts_test Mp_test ...
        ess_test I_test V_test stable_test];

end

%% Performance Comparison Table

Results_Table = array2table(results, ...
    'VariableNames', ...
    {'Pole_Factor','Third_Pole','Settling_Time_s', ...
    'Overshoot_pct','Final_Error_mm', ...
    'Peak_Current_A','Peak_Voltage_V','Stable'});

% Results displayed once below, including requirement checks.

%% Performance Requirements Verification

Results_Table.Requirements_Met = ...
    Results_Table.Settling_Time_s <= Ts_desired & ...
    Results_Table.Overshoot_pct <= Mp_desired*100 & ...
    Results_Table.Final_Error_mm <= ess_max*1000 & ...
    Results_Table.Peak_Current_A <= Imax & ...
    Results_Table.Peak_Voltage_V <= Vmax & ...
    Results_Table.Stable == 1;

disp('Performance Requirements Verification:');

disp(Results_Table);

writetable(Results_Table,Maglev_result_path('Parametric_Current_Sweep.csv'));
save(Maglev_result_path('Parametric_Current_Sweep.mat'),'Results_Table');
