%% MAGLEV SYSTEM - Equilibrium Point

%% Load Physical Parameters
if ~isappdata(0,'Maglev_ActiveRun')
    Maglev_parameters;
end

%% Operating Point
xe = 0.01;
ve = 0;

%% Equilibrium Current
ie = sqrt((2*m*g*xe^2)/Km);

%% Equilibrium Voltage
Ve = (Rc + Rs)*ie;

%% Equilibrium State Vector
Xe = [xe; ve; ie];

%% Display Results
disp('Equilibrium Current [A]:');
disp(ie);

disp('Equilibrium Voltage [V]:');
disp(Ve);

disp('Equilibrium State Vector:');
disp(Xe);
