clc; clear all; close all;  % Initialize console, variables, and close all windows

% Define link lengths
l1 = 106;  % Length of the first link (mm)
l2 = 77;   % Length of the second link (mm)
l3 = 50;   % Length of the third link (mm)
l4 = 137;  % Length of the fourth link (mm)
l5 = -8;   % Vertical offset of the fourth link (mm)

theta_root = 30;  % Root angle (deg)
len_ab = 75;      % Length of link AB (mm)

W = 2;  % Mass (kg)

y_min = -200;  % Minimum y value (mm)
y_max = -70;   % Maximum y value (mm)

% Define angle range for calculation
theta = -pi/2 : 0.001 : pi/1;  % theta range (from -90 degrees to 180 degrees)

W = 9.81 * W;    % Convert mass to weight (N)

% Define coordinates of point (a, b)
a = len_ab * cos(theta_root * pi / 180);  % x coordinate of point a
b = len_ab * sin(theta_root * pi / 180);  % y coordinate of point b

% Calculate angle beta and DE length
beta = atan(l5 / l4);            % Calculate angle beta
len_de = sqrt(l4^2 + l5^2);      % Calculate length of DE

% Calculate L1
L1 = sqrt((a - l1 * cos(theta)).^2 + (b - l1 * sin(theta)).^2);

% Calculate L2
L2 = 1/(2 * l2) * (l3^2 - l1^2 - l2^2 - a^2 - b^2 + 2 * l1 * (a * cos(theta) + b * sin(theta)));

% Calculate angle alpha (improved quadrant handling with atan2)
alpha = atan2(b - l1 * sin(theta), a - l1 * cos(theta));

% Calculate phi angle using the ratio of L2 and L1
ratio = L2 ./ L1;

% Pre-allocate phi and phi_2 arrays
phi = zeros(size(theta));   % phi array
phi2 = zeros(size(theta));  % phi_2 array

% Calculate phi and phi_2 for each theta value
for i = 1:length(theta)
    % Set phi to NaN if ratio is outside the acos function range
    if (ratio(i) > 1) || (ratio(i) < -1)
        phi(i) = NaN;
        phi2(i) = NaN;
    else
        % Calculate phi and phi_2 using acos
        phi(i) = alpha(i) - acos(ratio(i));  % First possible phi value
        if( phi(i) > pi )
            phi(i) = phi(i) - 2*pi;
        elseif( phi(i) < -pi)
            phi(i) = phi(i) + 2*pi;
        end
        
        % Calculate second possible phi value
        phi2(i) = alpha(i) + acos(ratio(i));
        if( phi2(i) > pi )
            phi2(i) = phi2(i) - 2*pi;
        elseif( phi2(i) < -pi)
            phi2(i) = phi2(i) + 2*pi;
        end
    end
end

% Calculate angle of line DC from x-axis
theta_k = atan2((b+l2*sin(phi)-l1*sin(theta)),(a+l2*cos(phi)-l1*cos(theta)));

% Calculate x, y coordinates of point E
E_x = l1 * cos(theta) - l4 * cos(theta_k) + l5 * sin(theta_k);
E_y = l1 * sin(theta) - l4 * sin(theta_k) - l5 * cos(theta_k);

% Minimum and maximum values and indices of E_y
[E_y_min, min_idx] = min(E_y);
[E_y_max, max_idx] = max(E_y);

% Find indices where E_y satisfies y_min and y_max range
idx_gt_low = find(E_y(min_idx:max_idx) > y_min, 1) + min_idx - 1;
idx_gt_up = find(E_y(min_idx:max_idx) > y_max, 1) + min_idx - 1;

% Store trimmed values (E_x, E_y, theta, phi)
E_x_cut = E_x(idx_gt_low:idx_gt_up);
E_y_cut = E_y(idx_gt_low:idx_gt_up);
theta_cut = theta(idx_gt_low:idx_gt_up);
theta_k_cut = theta_k(idx_gt_low:idx_gt_up);
phi_cut = phi(idx_gt_low:idx_gt_up);

% Calculate torque when point A is the power source
FDx = (len_de * cos(theta_k_cut + beta) * W) ./ ((-tan(phi_cut)+tan(theta_k_cut))*l3.*cos(theta_k_cut)*2);
FDy = -W/2 + tan(phi_cut).*FDx;
tau_A = l1 * (FDy.*cos(theta_cut) - FDx.*sin(theta_cut));
tau_A = tau_A * 1e-3;  % Convert units from Nmm to Nm

% Calculate torque when point B is the power source
FCx = -W ./ (2*(-tan(theta_cut)+tan(theta_k_cut))) .* (1 + len_de / l3 * cos(theta_k_cut + beta) ./ cos(theta_k_cut));
FCy = -W/2 + tan(theta_cut) .* FCx;
tau_B = l2 * (FCy.*cos(phi_cut) - FCx.*sin(phi_cut));
tau_B = tau_B * 1e-3;  % Convert units from Nmm to Nm

% Create subplots to visualize results
figure('units','normalized','outerposition',[0 0 1 1]);

% Plot relationship between theta and tau_A
subplot(2,4,1);
plot(rad2deg(theta_cut), tau_A, 'r' ,'LineWidth',2);
title("theta vs tau_A");
xlabel('\theta (deg)');
ylabel('torque (Nm)');
grid on;
legend('\tau_A');

% Plot relationship between phi and tau_B
subplot(2,4,2);
plot(rad2deg(phi_cut), tau_B, 'b','LineWidth',2);
title("phi vs tau_B");
xlabel('\phi (deg)');
ylabel('torque (Nm)');
grid on;
legend('\tau_B');

% Plot relationship between E_y and torque
subplot(2,4,3);
plot(E_y_cut, tau_A, 'r', 'LineWidth',2);
hold on;
plot(E_y_cut, tau_B, 'b', 'LineWidth',2);
title("E_y vs torque");
xlabel('E_y (mm)');
ylabel('torque (Nm)');
grid on;
legend('\tau_A', '\tau_B');

% Plot relationship between theta and phi
subplot(2,4,4);
plot(rad2deg(theta), rad2deg(phi),'r','LineWidth',2);
hold on;
plot(rad2deg(theta), rad2deg(phi2),'r','LineWidth',2)
title("theta vs phi");
xlabel('\theta (deg)');
ylabel('\phi (deg)');
axis equal;
grid on;

% Plot trajectory of point E
subplot(2,4,5);
plot(E_x_cut,E_y_cut,'r','LineWidth',2);
title("Trajectory of the point E");
xlabel('x (mm)');
ylabel('y (mm)');
axis equal;
grid on;
grid minor;
% legend('E');
xlim([-120, 120]);
ylim([-250, 0]);

% Plot relationship between theta and E_y
subplot(2,4,6);
plot(rad2deg(theta_cut), E_y_cut, 'r' ,'LineWidth',2);
title("theta vs E_y");
xlabel('\theta (deg)');
ylabel('y (mm)');
grid on;

% Plot relationship between phi and E_y
subplot(2,4,7);
plot(rad2deg(phi_cut), E_y_cut, 'b' ,'LineWidth',2);
title("phi vs E_y");
xlabel('\phi(deg)');
ylabel('y (mm)');
grid on;

figure();
% Plot trajectory of point E
plot(E_x_cut,E_y_cut,'r','LineWidth',3);
title("Trajectory of the point E");
xlabel('x (mm)');
ylabel('y (mm)');
axis equal;
grid on;
grid minor;
% legend('E');
xlim([-120, 120]);
ylim([-250, 0]);
