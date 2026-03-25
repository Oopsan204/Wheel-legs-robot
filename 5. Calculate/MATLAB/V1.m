clc;         %% Clear workspace
clear all;    %% Declare symbolic variables
syms theta_hip theta_2 theta_3 theta_4 theta_5 real
syms x x_dot theta theta_dot delta delta_dot TL TR real
syms M m R L Iw Itheta Id D g real

%% Four-bar linkage model
% length
l1 = 40;  % length of first link AB (mm)
l2 = 40;  % length of second link BE
l3 = 40;  % length of third link DC
l4 = 40;  % length of fourth link DE
l23 = 40; % length of link BC
% mass
m1 = 1000;   % mass of first link AB (g)
m2 = 1000;   % mass of second link BE (g)
m3 = 1000;   % mass of third link DC (g)
m4 = 1000;   % mass of fourth link DE (g)
m23 = 1000;  % mass of link BC (g)


function [x, y, L_leg] = four_bar_linkage(theta_hip, theta2, theta3, theta4, theta5)
    l_BD = sqrt(l1^2 + l2^2 - 2*l1*l2*cos(theta_hip+ pi/4))  % length of BD
    theta2 = asin((l4*sin(theta_hip + pi/4)) / l_BD) % angle of link BE and BD
    theta3 = acos((l_BD^2 + l23^2 - l3^2) / (2*l_BD*l23)) % angle of link DC and BD
    theta4 = pi - (theta_hip + theta2 + theta3) % angle of link DE and BD
    theta5 = pi - asin((l_BD*sin(theta3)) / l3) % angle of link DE and DC
    L0 = l2*sin(theta_hip) + l1*sin(theta4)
    theta0 = theta_hip + asin(l1*sin(theta_hip + theta4) / L0)

    % calculate center of mass position
    x0 = (L0 + l) * cos(theta0);
    y0 = (L0 + l) * sin(theta0);

    x1 = 1/2 * l1 * cos(theta4 - theta0);
    y1 = 1/2 * l1 * sin(theta4 - theta0);

    x2 = l1 * cos(theta4 - theta0) - 1/2 * l2 * cos(theta_hip - theta0);
    y2 = l1 * sin(theta4 - theta0) - 1/2 * l2 * sin(theta_hip - theta0);

    x23 = (l1 + 1/2 * l23) * cos(theta4 - theta0);
    y23 = (l1 + 1/2 * l23) * sin(theta4 - theta0);

    x3 = (l1 + l23) * cos(theta4 - theta0) + 1/2 * l3 * cos(theta4 - theta0 + theta5);
    y3 = (l1 + l23) * sin(theta4 - theta0) + 1/2 * l3 * sin(theta4 - theta0 + theta5);

    xc = (x0*m0 + 2*x1*m1 + 2*x2*m2 + 2*x23*m23 + x3*m3) / (m0 + 2*m1 + 2*m2 + 2*m23 + m3);
    yc = (y0*m0 + 2*y1*m1 + 2*y2*m2 + 2*y23*m23 + y3*m3) / (m0 + 2*m1 + 2*m2 + 2*m23 + m3);
    L = sqrt(xc^2 + yc^2);  % length of leg

    x = xc;
    y = yc;
    L_leg = L;
end

%% State and control vectors
X = [x; x_dot; theta; theta_dot; delta; delta_dot];
U = [TL; TR];

% x_dot_dot = ((TL + TR) - M*R*L*theta_dot_dot*cos(theta) + M*L*theta_dot^2*sin(theta)) / (R*(M + 2*m) + 2*Iw/ R^2)
% theta_dot_dot = (M*g*L*sin(theta) - M*x_dot_dot*L*cos(theta) - (TL + TR)) / (Itheta + M*L^2)
% yaw_dot_dot = (TR - TL)  / (R * (m*D + (Iw * D) / R^2 + (2*Iyaw) / D))

%% Nonlinear system equations f(x, u)
f1 = x_dot;
f2 = (R*(TL + TR) - M*R*L*theta_dot^2*sin(theta)) / (2*Iw + (M + 2*m)*R^2);
f3 = theta_dot;
f4 = ((TL + TR)*L - M*g*L*sin(theta)) / (M*L^2 + Itheta);
f5 = delta_dot;
f6 = D*(TR - TL) / (2*Iw*D^2 / R^2 + 2*m*D^2 + Id);

f = [f1; f2; f3; f4; f5; f6];

% f1 = (R*(TL + TR) - M*R*L*theta_dot^2*sin(theta)) / (2*Iw + (M + 2*m)*R^2);
% f2 = ((TL + TR)*L - M*g*L*sin(theta)) / (M*L^2 + Itheta);
% f3 = D*(TR - TL) / (2*Iw*D^2 / R^2 + 2*m*D^2 + Id);

% f = [f1; f2; f3];

%% Calculate Jacobian derivatives
A = jacobian(f, X);
B = jacobian(f, U);

%% Linearize the system around the equilibrium point
% cos(theta) = 1, sin(theta) = 0
A_eq = subs(A, {x, x_dot, theta, theta_dot, delta, delta_dot}, {0, 0, 0, 0, 0, 0});
B_eq = subs(B, {x, x_dot, theta, theta_dot, delta, delta_dot}, {0, 0, 0, 0, 0, 0});



