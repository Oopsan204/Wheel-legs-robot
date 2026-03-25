function robot_lqr_model()
%% Physical parameters
M = 1.56;       % kg
m = 0.014;      % kg
R = 0.05;       % m
L = 0.111;      % m
D = 0.325;      % m
Iw = 0.0005;    % kg·m²
Itheta = 0.01;  % kg·m²
Id = 0.002;     % kg·m²
g = 9.8;        % m/s²

%% Calculate intermediate coefficients
mtot = M + 2*m;

% Dynamic coefficients for A, B matrices
a2 = R / (2*Iw + mtot*R^2);
a4 = L / (M*L^2 + Itheta);
a6 = D / (2*Iw*D^2 / R^2 + 2*m*D^2 + Id);

%% Matrix A
A = zeros(6);
A(1,2) = 1;
A(3,4) = 1;
A(5,6) = 1;
A(2,4) = -M*R*L*g / (2*Iw + mtot*R^2);  % linearization sin(theta) ~ theta
A(4,3) = -M*g*L^2 / (M*L^2 + Itheta);

%% Matrix B
B = zeros(6,2);
B(2,:) = [a2, a2];
B(4,:) = [a4, a4];
B(6,:) = [-a6, a6];

%% LQR weighting matrices
Q = diag([6000, 1, 1000, 100, 1000, 1]);
R_mat = diag([100, 25]);

%% Calculate K using LQR
K = lqr(A, B, Q, R_mat);    %% Display results
fprintf('--- Matrix A:\n'); disp(A);
fprintf('--- Matrix B:\n'); disp(B);
fprintf('--- Matrix K (LQR gain):\n'); disp(K);    %% Check system stability (eigenvalues)
A_cl = A - B*K;
eig_vals = eig(A_cl);
fprintf('--- Eigenvalues of closed-loop system:\n'); disp(eig_vals);    %% Step response simulation
T = 0:0.01:5;
x0 = [0.1; 0; 0.1; 0; 0; 0];  % initial offset state
sys_cl = ss(A_cl, [], eye(6), []);
[Y, ~] = initial(sys_cl, x0, T);    figure;
plot(T, Y(:,1), 'r', 'LineWidth', 2); hold on;
plot(T, Y(:,3), 'b', 'LineWidth', 2);
plot(T, Y(:,5), 'g', 'LineWidth', 2);
legend('x (position)', 'theta (angle)', 'delta (yaw)');
title('State Response under LQR Control');
xlabel('Time (s)');
ylabel('State');
grid on;
grid on;
end
