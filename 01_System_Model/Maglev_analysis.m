%% MAGLEV SYSTEM - System Analysis

%% Load Linearized Model
if ~isappdata(0,'Maglev_ActiveRun')
    Maglev_linearization;
end

%% Eigenvalue Analysis

eigenvalues = eig(A);

disp('Open-Loop Eigenvalues:');
disp(eigenvalues);

%% Open-Loop Pole Distribution

figure('Color','w','Position',[100 100 900 550]);
hold on;

%% Stability Regions

patch([-60 0 0 -60], [-20 -20 20 20], ...
      [0.90 0.96 0.92], 'EdgeColor','none');

patch([0 60 60 0], [-20 -20 20 20], ...
      [1.00 0.92 0.92], 'EdgeColor','none');

%% Real and Imaginary Axes

xline(0,'--','Color',[0.4 0.4 0.4]);
yline(0,'--','Color',[0.4 0.4 0.4]);

%% Plot Eigenvalues

for k = 1:length(eigenvalues)

    p = eigenvalues(k);

    if real(p) < 0
        color = [0.12 0.52 0.35];
    else
        color = [0.82 0.20 0.20];
    end

    plot(real(p),imag(p),'x', ...
        'Color',color, ...
        'MarkerSize',13, ...
        'LineWidth',2.5);

    text(real(p),imag(p)+2, ...
        sprintf('%.2f',real(p)), ...
        'HorizontalAlignment','center', ...
        'FontSize',11, ...
        'FontWeight','bold', ...
        'Color',color);
end

%% Region Labels

text(-30,17,'STABLE REGION', ...
    'HorizontalAlignment','center', ...
    'Color',[0.12 0.52 0.35], ...
    'FontWeight','bold');

text(30,17,'UNSTABLE REGION', ...
    'HorizontalAlignment','center', ...
    'Color',[0.82 0.20 0.20], ...
    'FontWeight','bold');

%% Formatting

title('Open-Loop Pole Distribution','FontSize',16);
subtitle('Maglev System | Operating Point: 10 mm');

xlabel('Real Axis (s^{-1})');
ylabel('Imaginary Axis (s^{-1})');

xlim([-60 60]);
ylim([-20 20]);

set(gca,'FontSize',12,'FontName','Arial');
grid on;
box on;

hold off;

%% Export Figure

Maglev_export_figure(gcf,'Open_Loop_Poles.png');

%% Controllability Analysis

Co = ctrb(A,B);
rank_Co = rank(Co);

disp('Controllability Matrix:');
disp(Co);

disp('Controllability Rank:');
disp(rank_Co);

%% Observability Analysis

Ob = obsv(A,C);

rank_Ob = rank(Ob);

disp('Observability Matrix:');
disp(Ob);

disp('Observability Rank:');
disp(rank_Ob);
