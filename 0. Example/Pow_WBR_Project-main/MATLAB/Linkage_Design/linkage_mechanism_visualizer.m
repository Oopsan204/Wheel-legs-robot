function linkage_mechanism_correct()
    clc; clear; close all;
    
    %% Parameters from linkage_calculator.m - CORRECTED UNDERSTANDING
    l1 = 106;  % Length of first link (mm)
    l2 = 77;   % Length of second link (mm)  
    l3 = 50;   % Length of third link (mm)
    l4 = 137;  % Length of fourth link (mm)
    l5 = -8;   % Vertical offset (mm)
    
    theta_root = 30;  % Fixed angle of link AB (deg)
    len_ab = 75;      % Length of link AB (mm) - FIXED LINK
    
    %% Example configuration
    theta = 60 * pi/180;  % Input angle
    
    %% Calculate all positions
    [points, angles] = calculate_positions(l1, l2, l3, l4, l5, theta_root, len_ab, theta);
    
    %% Visualize static
    visualize_linkage(points, angles, l1, l2, l3, l4, l5, len_ab);
    
    %% Create interactive version
    create_interactive_linkage(l1, l2, l3, l4, l5, theta_root, len_ab);
end

function [points, angles] = calculate_positions(l1, l2, l3, l4, l5, theta_root, len_ab, theta)
    % Calculate coordinates of point A (from link AB)
    a = len_ab * cos(theta_root * pi / 180);  % A_x coordinate
    b = len_ab * sin(theta_root * pi / 180);  % A_y coordinate
    
    % Calculate coordinates of point B (the other end of link AB)
    % Assuming B is at origin for this link AB of length len_ab
    B_x = 0;  % B at origin
    B_y = 0;
    A_x = a;  % A at (a,b)
    A_y = b;
    
    % Point from l1 link (input point)
    P1_x = l1 * cos(theta);
    P1_y = l1 * sin(theta);
    
    % Calculate L1 and L2 from original equations
    L1 = sqrt((a - l1 * cos(theta))^2 + (b - l1 * sin(theta))^2);
    L2 = 1/(2 * l2) * (l3^2 - l1^2 - l2^2 - a^2 - b^2 + 2 * l1 * (a * cos(theta) + b * sin(theta)));
    alpha = atan2(b - l1 * sin(theta), a - l1 * cos(theta));
    ratio = L2 / L1;
    
    if (ratio > 1) || (ratio < -1)
        error('Invalid configuration - linkage cannot close');
    end
    
    % Calculate phi angle
    phi = alpha - acos(ratio);
    if phi > pi, phi = phi - 2*pi; end
    if phi < -pi, phi = phi + 2*pi; end
    
    % Calculate coordinates based on original equations
    % Point C from A using l2 and phi
    C_x = a + l2 * cos(phi);
    C_y = b + l2 * sin(phi);
    
    % Calculate theta_k (angle of line from P1 to C)
    theta_k = atan2((C_y - P1_y), (C_x - P1_x));
    
    % Point D on line P1C at distance l3 from P1
    D_x = P1_x + l3 * cos(theta_k);
    D_y = P1_y + l3 * sin(theta_k);
    
    % Calculate beta and effective length DE
    beta = atan(l5 / l4);
    len_de = sqrt(l4^2 + l5^2);
    
    % End-effector E coordinates (from original calculation)
    E_x = l1 * cos(theta) - l4 * cos(theta_k) + l5 * sin(theta_k);
    E_y = l1 * sin(theta) - l4 * sin(theta_k) - l5 * cos(theta_k);
    
    % Store all points
    points = struct('A', [A_x, A_y], 'B', [B_x, B_y], ...
                   'P1', [P1_x, P1_y], 'C', [C_x, C_y], ...
                   'D', [D_x, D_y], 'E', [E_x, E_y]);
    
    angles = struct('theta', theta, 'phi', phi, 'theta_k', theta_k, ...
                   'beta', beta, 'theta_root', theta_root, ...
                   'L1', L1, 'L2', L2, 'len_de', len_de);
end

function visualize_linkage(points, angles, l1, l2, l3, l4, l5, len_ab)
    figure('Position', [100, 100, 1400, 900], 'Name', '4-Bar Linkage - CORRECT Structure');
    hold on; grid on; axis equal;
    
    %% Draw coordinate system
    quiver(0, 0, 50, 0, 'k-', 'LineWidth', 2, 'MaxHeadSize', 0.3);
    quiver(0, 0, 0, 50, 'k-', 'LineWidth', 2, 'MaxHeadSize', 0.3);
    text(55, -5, 'X', 'FontSize', 12, 'FontWeight', 'bold');
    text(-5, 55, 'Y', 'FontSize', 12, 'FontWeight', 'bold');
    
    %% Draw links based on CORRECT understanding
    
    % Link AB (FIXED link, length = 75mm, angle = 30°)
    plot([points.B(1), points.A(1)], [points.B(2), points.A(2)], ...
         'k-', 'LineWidth', 8, 'DisplayName', sprintf('Link AB (FIXED, %dmm)', len_ab));
    
    % Link 1: From origin to P1 (length l1, variable angle theta)
    plot([0, points.P1(1)], [0, points.P1(2)], ...
         'r-', 'LineWidth', 5, 'DisplayName', sprintf('Link 1 (%dmm)', l1));
    
    % Link 2: From A to C (length l2, variable angle phi)  
    plot([points.A(1), points.C(1)], [points.A(2), points.C(2)], ...
         'b-', 'LineWidth', 5, 'DisplayName', sprintf('Link 2 (%dmm)', l2));
    
    % Connection P1 to C (forms closure)
    plot([points.P1(1), points.C(1)], [points.P1(2), points.C(2)], ...
         'm--', 'LineWidth', 3, 'DisplayName', 'Closure P1-C');
    
    % Link 3: From P1 to D (length l3, along P1-C direction)
    plot([points.P1(1), points.D(1)], [points.P1(2), points.D(2)], ...
         'g-', 'LineWidth', 5, 'DisplayName', sprintf('Link 3 (%dmm)', l3));
    
    % Link 4: From D to E (length l4 with offset l5)
    plot([points.D(1), points.E(1)], [points.D(2), points.E(2)], ...
         'c-', 'LineWidth', 5, 'DisplayName', sprintf('Link 4 (%dmm)', l4));
    
    %% Draw points with proper labels
    point_data = {
        {points.B, 'B\n(Origin)', 'k', 14};
        {points.A, 'A\n(End of AB)', 'k', 14};
        {points.P1, 'P1\n(End of Link1)', 'r', 12};
        {points.C, 'C\n(End of Link2)', 'b', 12};
        {points.D, 'D\n(On P1-C)', 'g', 12};
        {points.E, 'E\n(End-Effector)', 'c', 16};
    };
    
    for i = 1:length(point_data)
        data = point_data{i};
        plot(data{1}(1), data{1}(2), 'o', 'Color', data{3}, ...
             'MarkerSize', data{4}, 'MarkerFaceColor', data{3}, ...
             'LineWidth', 2, 'MarkerEdgeColor', 'white');
        text(data{1}(1) + 12, data{1}(2) + 12, data{2}, ...
             'FontSize', 11, 'FontWeight', 'bold', 'Color', data{3}, ...
             'BackgroundColor', 'white', 'EdgeColor', data{3}, ...
             'HorizontalAlignment', 'center');
    end
    
    %% Add measurements
    % Fixed Link AB
    mid_AB = (points.A + points.B)/2;
    text(mid_AB(1), mid_AB(2) - 25, sprintf('Link AB = %d mm (FIXED)', len_ab), ...
         'FontSize', 12, 'Color', 'k', 'FontWeight', 'bold', ...
         'BackgroundColor', 'yellow', 'EdgeColor', 'k', 'HorizontalAlignment', 'center');
    
    % Variable links
    mid_P1 = (points.P1)/2;
    text(mid_P1(1) - 30, mid_P1(2) + 20, sprintf('l? = %d mm', l1), ...
         'FontSize', 11, 'Color', 'r', 'FontWeight', 'bold', ...
         'BackgroundColor', 'white', 'EdgeColor', 'r');
    
    mid_AC = (points.A + points.C)/2;
    text(mid_AC(1) + 20, mid_AC(2) + 15, sprintf('l? = %d mm', l2), ...
         'FontSize', 11, 'Color', 'b', 'FontWeight', 'bold', ...
         'BackgroundColor', 'white', 'EdgeColor', 'b');
    
    mid_P1D = (points.P1 + points.D)/2;
    text(mid_P1D(1) - 35, mid_P1D(2) - 20, sprintf('l? = %d mm', l3), ...
         'FontSize', 11, 'Color', 'g', 'FontWeight', 'bold', ...
         'BackgroundColor', 'white', 'EdgeColor', 'g');
    
    mid_DE = (points.D + points.E)/2;
    text(mid_DE(1) + 20, mid_DE(2) - 25, sprintf('l? = %d mm', l4), ...
         'FontSize', 11, 'Color', 'c', 'FontWeight', 'bold', ...
         'BackgroundColor', 'white', 'EdgeColor', 'c');
    
    % Current distance P1-C
    dist_P1C = sqrt((points.C(1)-points.P1(1))^2 + (points.C(2)-points.P1(2))^2);
    mid_P1C = (points.P1 + points.C)/2;
    text(mid_P1C(1), mid_P1C(2) + 25, sprintf('P1C = %.1f mm', dist_P1C), ...
         'FontSize', 10, 'Color', 'm', 'FontWeight', 'bold', ...
         'BackgroundColor', 'white', 'EdgeColor', 'm', 'HorizontalAlignment', 'center');
    
    %% Draw angles
    % Input angle theta (Link 1)
    if angles.theta ~= 0
        arc_theta = linspace(0, angles.theta, 30);
        r_theta = 30;
        plot(r_theta*cos(arc_theta), r_theta*sin(arc_theta), 'r-', 'LineWidth', 4);
        text(35, 20, sprintf('? = %.1f°', rad2deg(angles.theta)), ...
             'FontSize', 12, 'Color', 'r', 'FontWeight', 'bold', ...
             'BackgroundColor', 'white', 'EdgeColor', 'r');
    end
    
    % Angle phi (Link 2 from A)
    phi_start = atan2(points.A(2), points.A(1));
    if abs(angles.phi - phi_start) > 0.1
        arc_phi = linspace(phi_start, angles.phi, 30);
        r_phi = 25;
        plot(points.A(1)+r_phi*cos(arc_phi), points.A(2)+r_phi*sin(arc_phi), 'b-', 'LineWidth', 4);
        text(points.A(1)+30, points.A(2)+20, sprintf('? = %.1f°', rad2deg(angles.phi)), ...
             'FontSize', 12, 'Color', 'b', 'FontWeight', 'bold', ...
             'BackgroundColor', 'white', 'EdgeColor', 'b');
    end
    
    % Fixed angle theta_root (Link AB)
    arc_root = linspace(0, angles.theta_root*pi/180, 30);
    r_root = 35;
    plot(r_root*cos(arc_root), r_root*sin(arc_root), 'k-', 'LineWidth', 3);
    text(40, 30, sprintf('?? = %d° (FIXED)', angles.theta_root), ...
         'FontSize', 12, 'Color', 'k', 'FontWeight', 'bold', ...
         'BackgroundColor', 'white', 'EdgeColor', 'k');
    
    %% Title and information
    title('4-Bar Linkage: AB(fixed) + Variable Links', ...
          'FontSize', 16, 'FontWeight', 'bold');
    xlabel('X (mm)', 'FontSize', 14, 'FontWeight', 'bold');
    ylabel('Y (mm)', 'FontSize', 14, 'FontWeight', 'bold');
    
    % Information box with CORRECT structure
    info_text = {
        '\bf\fontsize{12}CORRECT Linkage Structure:';
        '• AB: Fixed link (75mm, 30°)';
        '• Link1: Variable (106mm, ?)';
        '• Link2: From A (77mm, ?)';  
        '• Closure: P1-C connection';
        '• Link3: P1 to D (50mm)';
        '• Link4: D to E with offset';
        '';
        '\bf\fontsize{11}Key Constraint:';
        '• AB is FIXED physical link';
        '• P1-C forms the 4-bar closure';
        '';
        sprintf('\\bf Current: ?=%.1f°, ?=%.1f°', rad2deg(angles.theta), rad2deg(angles.phi));
        sprintf('\\bf End-effector: (%.1f, %.1f) mm', points.E(1), points.E(2));
        sprintf('\\bf L1=%.1f, L2=%.3f', angles.L1, angles.L2);
    };
    
    text(-200, -300, info_text, 'FontSize', 10, ...
         'BackgroundColor', [0.9, 1, 0.9], 'EdgeColor', 'black', ...
         'VerticalAlignment', 'top');
    
    legend('Location', 'northeast', 'FontSize', 9);
    xlim([-250, 250]);
    ylim([-350, 150]);
    grid minor;
end

function create_interactive_linkage(l1, l2, l3, l4, l5, theta_root, len_ab)
    % Interactive version with slider
    fig = figure('Name', '4-Bar Linkage - Interactive (CORRECTED)', ...
                 'Position', [150, 150, 1400, 900], 'Color', 'white');
    
    % Create axes
    ax_main = axes('Position', [0.05, 0.25, 0.65, 0.65]);
    ax_traj = axes('Position', [0.75, 0.55, 0.23, 0.35]);
    
    % Parameter panel
    param_panel = uipanel('Position', [0.75, 0.25, 0.23, 0.25], ...
                         'Title', 'Current Parameters', ...
                         'FontSize', 12, 'FontWeight', 'bold');
    
    % Slider for theta
    slider_theta = uicontrol('Style', 'slider', ...
                            'Min', -90, 'Max', 180, 'Value', 45, ...
                            'Position', [100, 80, 500, 30], ...
                            'BackgroundColor', 'white');
    
    % Slider label
    slider_label = uicontrol('Style', 'text', ...
                           'Position', [100, 115, 500, 25], ...
                           'String', 'Input Angle ? (degrees): 45.0°', ...
                           'FontSize', 14, 'FontWeight', 'bold', ...
                           'BackgroundColor', 'white');
    
    % Control buttons
    uicontrol('Style', 'pushbutton', 'Position', [620, 80, 80, 30], ...
              'String', 'Reset', 'FontSize', 12, 'FontWeight', 'bold', ...
              'Callback', @(src,event) reset_linkage());
    
    uicontrol('Style', 'pushbutton', 'Position', [720, 80, 80, 30], ...
              'String', 'Animate', 'FontSize', 12, 'FontWeight', 'bold', ...
              'Callback', @(src,event) animate_linkage());
    
    % Parameter displays
    text_theta = uicontrol('Style', 'text', 'Parent', param_panel, ...
                          'Position', [10, 120, 200, 20], ...
                          'String', '? = 45.0°', 'FontSize', 11, ...
                          'HorizontalAlignment', 'left');
    
    text_phi = uicontrol('Style', 'text', 'Parent', param_panel, ...
                        'Position', [10, 95, 200, 20], ...
                        'String', '? = 0.0°', 'FontSize', 11, ...
                        'HorizontalAlignment', 'left');
    
    text_pos = uicontrol('Style', 'text', 'Parent', param_panel, ...
                        'Position', [10, 70, 200, 20], ...
                        'String', 'E: (0.0, 0.0)', 'FontSize', 11, ...
                        'HorizontalAlignment', 'left');
    
    text_valid = uicontrol('Style', 'text', 'Parent', param_panel, ...
                          'Position', [10, 45, 200, 20], ...
                          'String', 'Status: Valid', 'FontSize', 11, ...
                          'HorizontalAlignment', 'left', ...
                          'ForegroundColor', 'green');
    
    % Trajectory storage
    trajectory_x = [];
    trajectory_y = [];
    
    % Set callback
    set(slider_theta, 'Callback', @(src,event) update_display());
    
    % Initial display
    update_display();
    
    % Nested functions
    function update_display()
        theta_deg = get(slider_theta, 'Value');
        theta = theta_deg * pi/180;
        
        % Update label
        set(slider_label, 'String', sprintf('Input Angle ? (degrees): %.1f°', theta_deg));
        
        try
            % Calculate positions
            [points, angles] = calculate_positions(l1, l2, l3, l4, l5, theta_root, len_ab, theta);
            
            % Update parameter displays
            set(text_theta, 'String', sprintf('? = %.1f°', rad2deg(angles.theta)));
            set(text_phi, 'String', sprintf('? = %.1f°', rad2deg(angles.phi)));
            set(text_pos, 'String', sprintf('E: (%.1f, %.1f)', points.E(1), points.E(2)));
            set(text_valid, 'String', 'Status: Valid', 'ForegroundColor', 'green');
            
            % Store trajectory
            trajectory_x = [trajectory_x, points.E(1)];
            trajectory_y = [trajectory_y, points.E(2)];
            if length(trajectory_x) > 500
                trajectory_x = trajectory_x(end-499:end);
                trajectory_y = trajectory_y(end-499:end);
            end
            
            % Draw main linkage
            cla(ax_main);
            axes(ax_main);
            hold on; grid on; axis equal;
            
            % Coordinate system
            quiver(0, 0, 50, 0, 'k-', 'LineWidth', 2, 'MaxHeadSize', 0.3);
            quiver(0, 0, 0, 50, 'k-', 'LineWidth', 2, 'MaxHeadSize', 0.3);
            
            % Links
            plot([points.B(1), points.A(1)], [points.B(2), points.A(2)], 'k-', 'LineWidth', 6);
            plot([0, points.P1(1)], [0, points.P1(2)], 'r-', 'LineWidth', 4);
            plot([points.A(1), points.C(1)], [points.A(2), points.C(2)], 'b-', 'LineWidth', 4);
            plot([points.P1(1), points.C(1)], [points.P1(2), points.C(2)], 'm--', 'LineWidth', 2);
            plot([points.P1(1), points.D(1)], [points.P1(2), points.D(2)], 'g-', 'LineWidth', 4);
            plot([points.D(1), points.E(1)], [points.D(2), points.E(2)], 'c-', 'LineWidth', 4);
            
            % Points
            points_list = {points.B, points.A, points.P1, points.C, points.D, points.E};
            names = {'B', 'A', 'P1', 'C', 'D', 'E'};
            colors = {'k', 'k', 'r', 'b', 'g', 'c'};
            
            for i = 1:length(points_list)
                plot(points_list{i}(1), points_list{i}(2), 'o', ...
                     'Color', colors{i}, 'MarkerSize', 10, ...
                     'MarkerFaceColor', colors{i}, 'LineWidth', 2);
                text(points_list{i}(1) + 8, points_list{i}(2) + 8, names{i}, ...
                     'FontSize', 11, 'FontWeight', 'bold', 'Color', colors{i});
            end
            
            title(sprintf('Interactive 4-Bar Linkage (? = %.1f°)', rad2deg(angles.theta)), ...
                  'FontSize', 14, 'FontWeight', 'bold');
            xlabel('X (mm)', 'FontSize', 12);
            ylabel('Y (mm)', 'FontSize', 12);
            xlim([-200, 200]);
            ylim([-300, 100]);
            grid minor;
            
            % Draw trajectory
            cla(ax_traj);
            axes(ax_traj);
            hold on; grid on;
            
            plot(trajectory_x, trajectory_y, 'r-', 'LineWidth', 2);
            plot(points.E(1), points.E(2), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
            
            title('E Trajectory', 'FontSize', 12);
            xlabel('X (mm)', 'FontSize', 10);
            ylabel('Y (mm)', 'FontSize', 10);
            axis equal;
            grid minor;
            
        catch ME
            set(text_valid, 'String', 'Status: Invalid', 'ForegroundColor', 'red');
            axes(ax_main); cla;
            text(0, 0, 'Invalid Configuration', 'FontSize', 16, 'Color', 'red', ...
                 'HorizontalAlignment', 'center');
        end
    end
    
    function reset_linkage()
        set(slider_theta, 'Value', 45);
        trajectory_x = [];
        trajectory_y = [];
        update_display();
    end
    
    function animate_linkage()
        theta_values = linspace(-80, 170, 80);
        for theta_val = theta_values
            set(slider_theta, 'Value', theta_val);
            update_display();
            pause(0.08);
        end
    end
end