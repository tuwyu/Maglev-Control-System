%% MAGLEV SYSTEM - Linearization

%% Load Physical Parameters and Equilibrium Point
if ~isappdata(0,'Maglev_ActiveRun')
    Maglev_equilibrium;
end

%% Symbolic Variables
syms x1 x2 x3 u real

%% Nonlinear State Equations
f1 = x2;
f2 = g - (Km*x3^2)/(2*m*x1^2);
f3 = (u - (Rc+Rs)*x3)/Lc;

f = [f1; f2; f3];

h = x1;

disp('Nonlinear state equations f(x,u):');
disp(vpa(f,8));
disp('Output equation h(x):');
disp(h);

%% Jacobian Matrices
X = [x1; x2; x3];

A_sym = jacobian(f,X);
B_sym = jacobian(f,u);

C_sym = jacobian(h,X);
D_sym = jacobian(h,u);

%% Display Symbolic Matrices
disp('Symbolic A Matrix:');
disp(vpa(A_sym,8));

disp('Symbolic B Matrix:');
disp(vpa(B_sym,8));

disp('Symbolic C Matrix:');
disp(C_sym);

disp('Symbolic D Matrix:');
disp(D_sym);

%% Evaluation at Equilibrium Point


A = double(subs(A_sym, [x1 x2 x3 u], ...
                      [xe ve ie Ve]));

B = double(B_sym);
C = double(C_sym);
D = double(D_sym);

%% Display Numerical Matrices

disp('Numerical A Matrix:');
disp(A);

disp('Numerical B Matrix:');
disp(B);

disp('Numerical C Matrix:');
disp(C);

disp('Numerical D Matrix:');
disp(D);

%% Linear State-Space Model
sys_linear = ss(A,B,C,D);

disp('Linear State-Space Model:');
disp(sys_linear);
