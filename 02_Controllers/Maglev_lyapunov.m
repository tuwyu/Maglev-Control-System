%% MAGLEV SYSTEM - Lyapunov Stability Analysis

%% Load Existing Controller Designs

if ~isappdata(0,'Maglev_ActiveRun')
    Maglev_poleplacement;
end

if ~isappdata(0,'Maglev_ActiveRun')
    Maglev_observer;
end

if ~isappdata(0,'Maglev_ActiveRun')
    Maglev_lqr;
end

% Do not clear earlier output or close unrelated figures.

%% Closed-Loop System Matrices

% Pole Placement
A_pp = A - B*K;

% Integral Controller
A_int = A_aug - B_aug*K_aug;

% Observer Error Dynamics
A_obs_error = A - L*C;

% LQR with Integral Action
A_lqi = A_aug - B_aug*K_lqr_aug;

%% Combined Observer-Based Systems

% Observer-Based Integral Controller

A_combined_int = [
    A_int,       B_aug*Kx;
    zeros(3,4),  A_obs_error
];

% Observer-Based LQR Controller

A_combined_lqr = [
    A_lqi,       B_aug*Kx_lqr;
    zeros(3,4),  A_obs_error
];

%% System Definitions

system_names = {
    'Pole Placement'
    'Integral Controller'
    'Observer Error Dynamics'
    'LQR with Integral Action'
    'Observer-Based Integral'
    'Observer-Based LQR'
};

system_matrices = {
    A_pp
    A_int
    A_obs_error
    A_lqi
    A_combined_int
    A_combined_lqr
};

%% Initialize Results

N_systems = numel(system_matrices);

min_eig_P = zeros(N_systems,1);
residual_error = zeros(N_systems,1);

positive_definite = false(N_systems,1);
stable_system = false(N_systems,1);

P_lyap = cell(N_systems,1);

%% Lyapunov Stability Analysis

for k = 1:N_systems

    fprintf('\n========================================\n');
    fprintf('%s\n',system_names{k});
    fprintf('========================================\n');

    %% System Matrix

    M = system_matrices{k};

    n = size(M,1);

    %% Select Positive Definite Q Matrix

    Q_lyap = eye(n);

    %% Solve Lyapunov Equation

    % M'*P + P*M = -Q

    P = lyap(M',Q_lyap);

    % Remove numerical asymmetry
    P = (P+P')/2;

    P_lyap{k} = P;

    disp('Lyapunov Matrix P:');
    format short e;
    disp(P);

    %% Positive Definiteness Verification

    eig_P = eig(P);

    disp('Eigenvalues of P:');
    disp(eig_P);
    format short g;

    min_eig_P(k) = min(eig_P);

    [~,chol_flag] = chol(P);

    positive_definite(k) = chol_flag == 0;

    %% Lyapunov Equation Verification

    residual = M'*P + P*M + Q_lyap;

    residual_error(k) = ...
        norm(residual,'fro') / norm(Q_lyap,'fro');

    fprintf('Minimum Eigenvalue of P: %.8e\n', ...
        min_eig_P(k));

    fprintf('Relative Lyapunov Residual: %.8e\n', ...
        residual_error(k));

    %% Stability Verification

    stable_system(k) = ...
        positive_definite(k) && ...
        residual_error(k) < 1e-6;

    if stable_system(k)

        disp('P is positive definite.');
        disp('Lyapunov equation is satisfied.');
        disp('Asymptotically stable.');

    else

        disp('Stability verification requires review.');

    end

end

%% Final Results Table

Lyapunov_Results = table( ...
    system_names, ...
    min_eig_P, ...
    residual_error, ...
    positive_definite, ...
    stable_system, ...
    'VariableNames', { ...
    'System', ...
    'Minimum_Eigenvalue_P', ...
    'Relative_Residual', ...
    'Positive_Definite', ...
    'Stable'});

fprintf('\n===== LYAPUNOV STABILITY RESULTS =====\n');

disp(Lyapunov_Results);

%% Overall Conclusion

if all(stable_system)

    disp('All linear systems satisfy the Lyapunov stability conditions.');

else

    disp('Some systems require further investigation.');

end

writetable(Lyapunov_Results,Maglev_result_path('Lyapunov_Results.csv'));
save(Maglev_result_path('Lyapunov_Results.mat'),'Lyapunov_Results','P_lyap','system_matrices');
