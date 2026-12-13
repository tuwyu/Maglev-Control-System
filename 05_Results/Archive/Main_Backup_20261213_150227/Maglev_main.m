function Maglev_main(showFigures)
% MAGLEV CONTROL SYSTEMS PROJECT - single entry point (MATLAB R2023b)
% Maglev_main          : ordered calculations, save and display figures
% Maglev_main(true)    : also keep generated figures open
% Scripts intentionally execute in BASE workspace for existing Simulink models.
if nargin == 0, showFigures = true; end
validateattributes(showFigures,{'logical','numeric'},{'scalar'});
if isappdata(0,'Maglev_ActiveRun')
    error('A Maglev batch is already active.');
end
clc;
projectRoot = Maglev_setup();
cd(projectRoot);
runRoot = fullfile(projectRoot,'05_Results','Runs', ...
    ['Run_' datestr(now,'yyyymmdd_HHMMSS')]);
baseRoot = runRoot;
serial = 1;
while isfolder(runRoot)
    runRoot = sprintf('%s_%02d',baseRoot,serial);
    serial = serial+1;
end
mkdir(runRoot);
setappdata(0,'Maglev_ActiveRun',runRoot);
setappdata(0,'Maglev_ShowFigures',logical(showFigures));
oldVisible = get(groot,'DefaultFigureVisible');
cleanup = onCleanup(@() finishRun(oldVisible)); %#ok<NASGU>
if showFigures
    set(groot,'DefaultFigureVisible','on');
else
    set(groot,'DefaultFigureVisible','off');
end
logFile = Maglev_result_path('All_Calculations.txt');
diary(logFile);
format short g;
fprintf('\n==========================================================\n');
fprintf(' MAGLEV | CONTROL SYSTEMS PROJECT\n');
fprintf(' Single-axis magnetic levitation - nominal model\n');
fprintf(' MATLAB %s | %s\n',version,datestr(now));
fprintf('==========================================================\n');
fprintf('Final designs: Pole Placement + Integral and LQR + Integral\n');
fprintf('Both final Simulink designs use a full-order state observer.\n');
fprintf('Simscape validation: Not performed.\n');

% Order matters: the original baseline pole sweep sets preliminary p1/p2;
% the selected pole placement script then replaces them with final values.
stages = {
    'Physical System Parameters','Maglev_parameters';
    'Equilibrium Point','Maglev_equilibrium';
    'Nonlinear Equations and Linearization','Maglev_linearization';
    'Open-Loop Stability, Controllability and Observability','Maglev_analysis';
    'Baseline Pole Parametric Study (Exploratory)','Maglev_parametric_study';
    'Selected State Feedback / Pole Placement','Maglev_poleplacement';
    'Pole Placement with Integral Action','Maglev_integral';
    'Integral Pole Parametric Study','Maglev_integral_parametric';
    'Full-Order State Observer Design and Noise Test','Maglev_observer';
    'LQR with Integral Action (LQI) and Riccati Equation','Maglev_lqr';
    'Lyapunov Stability Verification','Maglev_lyapunov';
    'Linear Disturbance Rejection Test','Maglev_disturbance';
    'Linear vs Nonlinear: State Feedback','Maglev_linear_nonlinear_comparison';
    'Linear vs Nonlinear: Integral Controller','Maglev_integral_linear_nonlinear_comparison';
    'Final Observer-Based Nonlinear Controller Comparison','Maglev_final_comparison'};

for idx = 1:size(stages,1)
    fprintf('\n\n==========================================================\n');
    fprintf('%02d / %02d | %s\n',idx,size(stages,1),stages{idx,1});
    fprintf('==========================================================\n');
    before = findall(groot,'Type','figure');
    try
        % Calling by script name preserves the root Current Folder.
        evalin('base',stages{idx,2});
        if idx == 1
            names = {'Rc [ohm]';'Rs [ohm]';'Lc [H]';'Imax [A]'; ...
                'N [turns]';'m [kg]';'g [m/s^2]';'rb [m]';'Tb [m]';'Km'};
            values = evalin('base','[Rc;Rs;Lc;Imax;N;m;g;rb;Tb;Km]');
            disp(table(names,values,'VariableNames',{'Parameter','Value'}));
        end
        if idx == 4
            fprintf('Nominal open-loop stable: %d\n',evalin('base','all(real(eig(A))<0)'));
        end
        fprintf('[Stage completed: %s]\n',stages{idx,2});
    catch ME
        fprintf(2,'\nSTAGE FAILED: %s\n%s\n',stages{idx,2},getReport(ME,'extended','hyperlinks','off'));
        fprintf('Partial calculation log: %s\n',logFile);
        rethrow(ME);
    end
    if ~showFigures
        after = findall(groot,'Type','figure');
        % Only close figures created by this stage, not user's previous figures.
        for h = reshape(after,1,[])
            if ~any(h == before) && isgraphics(h,'figure')
                close(h);
            end
        end
    end
end

fprintf('\n\n==========================================================\n');
fprintf(' BASELINE COMPARISON | NOMINAL LINEAR REFERENCE TRACKING\n');
fprintf('==========================================================\n');
fprintf('Same 0.5 mm reference step; full-state feedback; no measurement noise.\n');
fprintf('This table is NOT a noisy observer-based nonlinear comparison.\n');
metric = {'Settling time [s]';'Overshoot [%]';'Final error [mm]'; ...
    'Peak velocity [mm/s]';'Peak current [A]';'Peak voltage [V]'};
pp = evalin('base','[Ts_integral;Mp_integral;ess_integral;velocity_peak_integral*1000;I_peak_integral;V_peak_integral]');
lqi = evalin('base','[Ts_lqr;Mp_lqr;ess_lqr;velocity_peak_lqr*1000;I_peak_lqr;V_peak_lqr]');
Final_Comparison = table(metric,pp,lqi,'VariableNames', ...
    {'Metric','Pole_Placement_Integral','LQR_Integral'});
disp(Final_Comparison);
assignin('base','Final_Comparison',Final_Comparison);
writetable(Final_Comparison,Maglev_result_path('Final_Linear_Controller_Comparison.csv'));
save(Maglev_result_path('Final_Linear_Controller_Comparison.mat'),'Final_Comparison');
fprintf('PP + I requirements met: %d\n',evalin('base','requirements_met_integral'));
fprintf('LQI requirements met: %d\n',evalin('base','requirements_met_lqr'));

% Combine already calculated response traces into one presentation figure.
f = figure('Color','w','Name','Final Linear Controller Comparison');
plot(evalin('base','t_integral'),evalin('base','position_integral'),'b','LineWidth',1.8);
hold on;
plot(evalin('base','t_lqr'),evalin('base','position_lqr'),'r--','LineWidth',1.8);
yline(evalin('base','(xe+reference_step)*1000'),':k','Reference');
xlabel('Time (s)'); ylabel('Ball position (mm)'); grid on;
legend('Pole Placement + Integral','LQR + Integral','Reference','Location','best');
title('Nominal Linear Reference Tracking - Full-State Feedback');
Maglev_export_figure(f,'Final_Linear_Controller_Comparison.png');
if ~showFigures, close(f); end

fprintf('\n==========================================================\n');
fprintf(' CALCULATION PIPELINE COMPLETE\n');
fprintf('==========================================================\n');
fprintf('Open the existing Simulink models after this run, e.g.:\n');
fprintf('  open_system(''Maglev_observer_control'')\n');
fprintf('  open_system(''Maglev_lqr_control'')\n');
fprintf('Final nonlinear comparison completed under nominal noise-free conditions.\n');
fprintf('Results folder: %s\n',runRoot);
fprintf('Full calculation log: %s\n',logFile);
end

function finishRun(oldVisible)
diary off;
set(groot,'DefaultFigureVisible',oldVisible);
if isappdata(0,'Maglev_ActiveRun'), rmappdata(0,'Maglev_ActiveRun'); end
if isappdata(0,'Maglev_ShowFigures'), rmappdata(0,'Maglev_ShowFigures'); end
end
