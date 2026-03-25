
    % ???nh ngh?a thông s? t? linkage_calculator.m
    l1 = 106;  % Chi??u dài khâu 1 (mm)
    l2 = 77;   % Chi??u dài khâu 2 (mm)
    l3 = 50;   % Chi??u dài khâu 3 (mm)
    l4 = 137;  % Chi??u dài khâu 4 (mm)
    l5 = -8;   % Offset th?ng ??ng khâu 4 (mm)
    
    theta_root = 30;  % Góc g?c (deg)
    len_ab = 75;      % Chi??u dài khâu AB (mm)
    
    % Ví d? v?i theta = 60 ??
    theta = -45 * pi/180;
    
    % Tính toán t? linkage_calculator.m
    a = len_ab * cos(theta_root * pi / 180);
    b = len_ab * sin(theta_root * pi / 180);
    
    % Tính L1, L2, alpha, phi
    L1 = sqrt((a - l1 * cos(theta))^2 + (b - l1 * sin(theta))^2);
    L2 = 1/(2 * l2) * (l3^2 - l1^2 - l2^2 - a^2 - b^2 + 2 * l1 * (a * cos(theta) + b * sin(theta)));
    alpha = atan2(b - l1 * sin(theta), a - l1 * cos(theta));
    ratio = L2 / L1;
    
    if (ratio > 1) || (ratio < -1)
        error('Invalid configuration');
    end
    
    phi = alpha - acos(ratio);
    if phi > pi
        phi = phi - 2*pi;
    elseif phi < -pi
        phi = phi + 2*pi;
    end
    
    % Tính theta_k và beta
    theta_k = atan2((b+l2*sin(phi)-l1*sin(theta)), (a+l2*cos(phi)-l1*cos(theta)));
    beta = atan(l5 / l4);
    len_de = sqrt(l4^2 + l5^2);
    
    % T??a ?? các ?i?m
    O = [0, 0];
    A = [a, b];
    B = [l1 * cos(theta), l1 * sin(theta)];
    C = [a + l2 * cos(phi), b + l2 * sin(phi)];
    D = [B(1) + l3 * cos(theta_k), B(2) + l3 * sin(theta_k)];
    E_x = l1 * cos(theta) - l4 * cos(theta_k) + l5 * sin(theta_k);
    E_y = l1 * sin(theta) - l4 * sin(theta_k) - l5 * cos(theta_k);
    E = [E_x, E_y];
    
    % V? mô hình
    figure('Name', '4-Bar Linkage Mechanism Visualization', 'Position', [50, 50, 1400, 900]);
    
    % Subplot chính - mô hình linkage
    subplot(2, 3, [1, 2, 4, 5]);
    hold on; grid on; axis equal;
    
    % V? h? tr?c t??a ??
    quiver(0, 0, 50, 0, 'k-', 'LineWidth', 1.5, 'MaxHeadSize', 0.3);
    quiver(0, 0, 0, 50, 'k-', 'LineWidth', 1.5, 'MaxHeadSize', 0.3);
    text(55, 0, 'X', 'FontSize', 12, 'FontWeight', 'bold');
    text(0, 55, 'Y', 'FontSize', 12, 'FontWeight', 'bold');
    
    % V? các khâu v?i màu s?c khác nhau
    % Ground link OA
    plot([O(1), A(1)], [O(2), A(2)], 'k-', 'LineWidth', 6, 'DisplayName', 'Ground Link OA');
    
    % Link 1 (OB) - Input link
    plot([O(1), B(1)], [O(2), B(2)], 'r-', 'LineWidth', 4, 'DisplayName', 'Link 1 (Input)');
    
    % Link 2 (AC) - Driven link
    plot([A(1), C(1)], [A(2), C(2)], 'b-', 'LineWidth', 4, 'DisplayName', 'Link 2');
    
    % Coupler BC
    plot([B(1), C(1)], [B(2), C(2)], 'm--', 'LineWidth', 3, 'DisplayName', 'Coupler BC');
    
    % Link 3 (BD) - Connecting link
    plot([B(1), D(1)], [B(2), D(2)], 'g-', 'LineWidth', 4, 'DisplayName', 'Link 3');
    
    % Link 4 (DE) - Output link
    plot([D(1), E(1)], [D(2), E(2)], 'c-', 'LineWidth', 4, 'DisplayName', 'Link 4 (Output)');
    
    % V? các ?i?m nút
    points = {O, A, B, C, D, E};
    point_names = {'O', 'A', 'B', 'C', 'D', 'E'};
    colors = {'k', 'k', 'r', 'b', 'g', 'c'};
    
    for i = 1:length(points)
        plot(points{i}(1), points{i}(2), 'o', 'Color', colors{i}, ...
             'MarkerSize', 10, 'MarkerFaceColor', colors{i}, 'LineWidth', 2);
        text(points{i}(1)+8, points{i}(2)+8, point_names{i}, ...
             'FontSize', 14, 'FontWeight', 'bold', 'Color', colors{i});
    end
    
    % Chú thích chi??u dài các khâu
    % Link 1
    mid1 = [l1/2*cos(theta), l1/2*sin(theta)];
    text(mid1(1)-20, mid1(2)+15, sprintf('l?? = %d mm', l1), ...
         'FontSize', 11, 'Color', 'r', 'FontWeight', 'bold', ...
         'BackgroundColor', 'white', 'EdgeColor', 'r');
    
    % Link 2
    mid2 = [(A(1)+C(1))/2, (A(2)+C(2))/2];
    text(mid2(1)+15, mid2(2)+10, sprintf('l? = %d mm', l2), ...
         'FontSize', 11, 'Color', 'b', 'FontWeight', 'bold', ...
         'BackgroundColor', 'white', 'EdgeColor', 'b');
    
    % Link 3
    mid3 = [(B(1)+D(1))/2, (B(2)+D(2))/2];
    text(mid3(1)-30, mid3(2)-15, sprintf('l? = %d mm', l3), ...
         'FontSize', 11, 'Color', 'g', 'FontWeight', 'bold', ...
         'BackgroundColor', 'white', 'EdgeColor', 'g');
    
    % Link 4
    mid4 = [(D(1)+E(1))/2, (D(2)+E(2))/2];
    text(mid4(1)+10, mid4(2)-20, sprintf('l? = %d mm', l4), ...
         'FontSize', 11, 'Color', 'c', 'FontWeight', 'bold', ...
         'BackgroundColor', 'white', 'EdgeColor', 'c');
    
    % Ground link
    midAB = [a/2, b/2];
    text(midAB(1)-10, midAB(2)-20, sprintf('AB = %d mm', len_ab), ...
         'FontSize', 11, 'Color', 'k', 'FontWeight', 'bold', ...
         'BackgroundColor', 'white', 'EdgeColor', 'k');
    
    % Offset l5
    if l5 ~= 0
        text(E(1)+15, E(2)+10, sprintf('l? = %d mm', l5), ...
             'FontSize', 11, 'Color', 'c', 'FontWeight', 'bold', ...
             'BackgroundColor', 'yellow');
    end
    
    % V? và chú thích các góc
    % Góc theta (Input angle)
    arc_theta = linspace(0, theta, 30);
    r_theta = 25;
    plot(r_theta*cos(arc_theta), r_theta*sin(arc_theta), 'r-', 'LineWidth', 3);
    text(30, 15, sprintf('? = %.1f°', rad2deg(theta)), ...
         'FontSize', 12, 'Color', 'r', 'FontWeight', 'bold', ...
         'BackgroundColor', 'white', 'EdgeColor', 'r');
    
    % Góc phi
    phi_start = atan2(A(2), A(1));
    arc_phi = linspace(phi_start, phi, 30);
    r_phi = 20;
    plot(A(1)+r_phi*cos(arc_phi), A(2)+r_phi*sin(arc_phi), 'b-', 'LineWidth', 3);
    text(A(1)+25, A(2)+15, sprintf('? = %.1f°', rad2deg(phi)), ...
         'FontSize', 12, 'Color', 'b', 'FontWeight', 'bold', ...
         'BackgroundColor', 'white', 'EdgeColor', 'b');
    
    % Góc theta_k
    arc_k = linspace(0, theta_k, 30);
    r_k = 20;
    plot(B(1)+r_k*cos(arc_k), B(2)+r_k*sin(arc_k), 'g-', 'LineWidth', 3);
    text(B(1)+25, B(2)-20, sprintf('?? = %.1f°', rad2deg(theta_k)), ...
         'FontSize', 12, 'Color', 'g', 'FontWeight', 'bold', ...
         'BackgroundColor', 'white', 'EdgeColor', 'g');
    
    % Góc theta_root
    arc_root = linspace(0, theta_root*pi/180, 30);
    r_root = 30;
    plot(r_root*cos(arc_root), r_root*sin(arc_root), 'k-', 'LineWidth', 2);
    text(35, 25, sprintf('?? = %d°', theta_root), ...
         'FontSize', 12, 'Color', 'k', 'FontWeight', 'bold', ...
         'BackgroundColor', 'white', 'EdgeColor', 'k');
    
    % Góc beta (n?u l5 ? 0)
    if l5 ~= 0
        text(D(1)+20, D(2)+20, sprintf('? = %.1f°', rad2deg(beta)), ...
             'FontSize', 11, 'Color', 'm', 'FontWeight', 'bold', ...
             'BackgroundColor', 'white', 'EdgeColor', 'm');
    end
    
    % Cài ??t ?? th?
    xlabel('X (mm)', 'FontSize', 14, 'FontWeight', 'bold');
    ylabel('Y (mm)', 'FontSize', 14, 'FontWeight', 'bold');
    title('4-Bar Linkage Mechanism with Parameters', 'FontSize', 16, 'FontWeight', 'bold');
    xlim([-50, 200]);
    ylim([-250, 100]);
    legend('Location', 'northeast', 'FontSize', 10);
    
    % Subplot thông s?
    subplot(2, 3, 3);
    axis off;
    info_text = {
        '\bf\fontsize{14}System Parameters:';
        '';
        sprintf('\\bf\\color{red}Link 1: l?? = %d mm', l1);
        sprintf('\\bf\\color{blue}Link 2: l? = %d mm', l2);
        sprintf('\\bf\\color{green}Link 3: l? = %d mm', l3);
        sprintf('\\bf\\color{cyan}Link 4: l? = %d mm', l4);
        sprintf('\\bf\\color{black}Ground: AB = %d mm', len_ab);
        sprintf('\\bf\\color{magenta}Offset: l? = %d mm', l5);
        '';
        '\bf\fontsize{14}Current Angles:';
        '';
        sprintf('\\bf\\color{red}Input: ? = %.1f°', rad2deg(theta));
        sprintf('\\bf\\color{blue}Driven: ? = %.1f°', rad2deg(phi));
        sprintf('\\bf\\color{green}Link3: ?? = %.1f°', rad2deg(theta_k));
        sprintf('\\bf\\color{black}Root: ?? = %d°', theta_root);
        sprintf('\\bf\\color{magenta}Beta: ? = %.1f°', rad2deg(beta));
        '';
        '\bf\fontsize{14}End-Effector Position:';
        '';
        sprintf('\\bf\\color{cyan}E_x = %.1f mm', E_x);
        sprintf('\\bf\\color{cyan}E_y = %.1f mm', E_y);
    };
    
    text(0.05, 0.95, info_text, 'Units', 'normalized', 'VerticalAlignment', 'top', ...
         'FontSize', 11, 'BackgroundColor', [0.95, 0.95, 0.95], 'EdgeColor', 'black');
    
    % Subplot qu? ??o ?i?m E
    subplot(2, 3, 6);
    
    % Tính qu? ??o cho nhi??u giá tr? theta
    theta_range = -pi/2 : 0.01 : pi;
    E_x_traj = zeros(size(theta_range));
    E_y_traj = zeros(size(theta_range));
    
    for i = 1:length(theta_range)
        th = theta_range(i);
        L1_i = sqrt((a - l1 * cos(th))^2 + (b - l1 * sin(th))^2);
        L2_i = 1/(2 * l2) * (l3^2 - l1^2 - l2^2 - a^2 - b^2 + 2 * l1 * (a * cos(th) + b * sin(th)));
        alpha_i = atan2(b - l1 * sin(th), a - l1 * cos(th));
        ratio_i = L2_i / L1_i;
        
        if (ratio_i <= 1) && (ratio_i >= -1)
            phi_i = alpha_i - acos(ratio_i);
            if phi_i > pi, phi_i = phi_i - 2*pi; end
            if phi_i < -pi, phi_i = phi_i + 2*pi; end
            
            theta_k_i = atan2((b+l2*sin(phi_i)-l1*sin(th)), (a+l2*cos(phi_i)-l1*cos(th)));
            E_x_traj(i) = l1 * cos(th) - l4 * cos(theta_k_i) + l5 * sin(theta_k_i);
            E_y_traj(i) = l1 * sin(th) - l4 * sin(theta_k_i) - l5 * cos(theta_k_i);
        else
            E_x_traj(i) = NaN;
            E_y_traj(i) = NaN;
        end
    end
    
    % V? qu? ??o
    plot(E_x_traj, E_y_traj, 'c-', 'LineWidth', 2, 'DisplayName', 'E Trajectory');
    hold on;
    plot(E_x, E_y, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r', 'DisplayName', 'Current E');
    
    xlabel('X (mm)', 'FontSize', 12);
    ylabel('Y (mm)', 'FontSize', 12);
    title('End-Effector Trajectory', 'FontSize', 14, 'FontWeight', 'bold');
    grid on; axis equal;
    legend('Location', 'best');
    xlim([-150, 150]);
    ylim([-300, 50]);
