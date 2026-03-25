function [A_num, B_num, K] = compute_ABK_robot()
clear all;    %% Declare symbolic variables
syms x x_dot theta theta_dot delta delta_dot TL TR real
syms M m R L Iw Itheta Id D g real

% State and control vectors
X = [x; x_dot; theta; theta_dot; delta; delta_dot];
U = [TL; TR];

%% Nonlinear system equations f(x, u)

f1 = x_dot;

f2 = (R*(TL + TR) - M*R*L*theta_dot^2*sin(theta)) / (2*Iw + (M + 2*m)*R^2);

f3 = theta_dot;

f4 = ((TL + TR)*L - M*g*L*sin(theta)) / (M*L^2 + Itheta);

f5 = delta_dot;

f6 = D*(TR - TL) / (2*Iw*D^2 / R^2 + 2*m*D^2 + Id);

f = [f1; f2; f3; f4; f5; f6];

%% Calculate Jacobian derivatives
A = jacobian(f, X)
B = jacobian(f, U)

%% Substitute values at equilibrium point
subs_list = {
    x, 0;
    x_dot, 0;
    theta, 0;
    theta_dot, 0;
    delta, 0;
    delta_dot, 0;
    TL, 0;
    TR, 0
    };

%% Substitute numerical values from Table 3
param_values = {
    M, 1.56;
    m, 0.014;
    R, 0.05;
    L, 0.111;
    Iw, 0.0005;
    Itheta, 0.01;
    Id, 0.002;
    D, 0.325;
    g, 9.8
    };    % Combine all substitutions into one list
all_substitutions = [subs_list; param_values];
% Convert cell array to old-new pairs for subs function
old_vars = all_substitutions(:,1);
new_vals = all_substitutions(:,2);

% Perform substitution
A_sub = subs(A, old_vars, new_vals);
B_sub = subs(B, old_vars, new_vals);
% Simplify
A_sub = simplify(A_sub);
B_sub = simplify(B_sub);
% Check if any symbolic variables remain
A_vars = symvar(A_sub);
B_vars = symvar(B_sub);
if ~isempty(A_vars) || ~isempty(B_vars)
    disp('Warning: Symbolic variables still remain unsubstituted:');
    if ~isempty(A_vars)
        disp('In matrix A:');
        disp(A_vars);
    end
    if ~isempty(B_vars)
        disp('In matrix B:');
        disp(B_vars);
    end
end

% Convert to numerical form
A_num = double(A_sub);
B_num = double(B_sub);    %% Q and R matrices (chosen according to document - equation 51)
Q = diag([6000, 1, 1000, 100, 1000, 1]);  % State error penalty
R = diag([100, 25]);                     % Control torque penalty

%% Calculate K using LQR
K = lqr(A_num, B_num, Q, R);    %% Display results
disp('===== Matrix A =====');
disp(A_num);

disp('===== Matrix B =====');
disp(B_num);

disp('===== Matrix K (LQR Gain) =====');
disp(K);
end
