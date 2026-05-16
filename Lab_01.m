clear;
clc;
close all;

%% 1. SYSTEM PARAMETERS

Jb      = 0.5;   % Beam inertia [kg*m^2]
mf      = 0.1;   % Ball mass [kg]
h       = 0.1;   % Ball height from pivot [m]
g       = 9.81;  % Gravity [m/s^2]

Jconst  = mf*h^2 + Jb;   % [kg*m^2]
 
fprintf('===== System Parameters =====\n');
fprintf('Beam inertia   Jb       = %.3f     kg*m^2\n', Jb);
fprintf('Ball mass      mf       = %.3f     kg\n',     mf);
fprintf('Height offset  h        = %.3f     m\n',      h);
fprintf('Gravity        g        = %.3f     m/s^2\n',  g);
fprintf('Jconst = mf*h^2 + Jb    = %.4f    kg*m^2\n', Jconst);

%% 2. STATE SPACE MODEL

fprintf('\n===== State-Space Model =====\n');

A = [0, (mf*g*h)/Jconst, 0, -(mf*g)/Jconst; 1, 0, 0, 0; 0, -g, 0, 0; 0, 0, 1, 0];
B = [1/Jconst; 0; 0; 0];
C = [0 0 0 1];     % Observe ball position
D = 0;

fprintf('A matrix:\n');  
disp(A)

fprintf('B matrix:\n');  
disp(B)

fprintf('C matrix:\n');  
disp(C)

fprintf('D matrix:\n');  
disp(D)