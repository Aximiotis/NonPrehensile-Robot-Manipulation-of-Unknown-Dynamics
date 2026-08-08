function draw_robot_with_base(base_x, base_y, q, l1, l2, l3, color, label)
    % Υπολογισμός θέσεων (σε σχέση με τη βάση)
    x0 = base_x; y0 = base_y;
    x1 = base_x + l1*cos(q(1)); y1 = base_y + l1*sin(q(1));
    x2 = x1 + l2*cos(q(1)+q(2)); y2 = y1 + l2*sin(q(1)+q(2));
    x3 = x2 + l3*cos(q(1)+q(2)+q(3)); y3 = y2 + l3*sin(q(1)+q(2)+q(3));

    % Σχεδίαση βραχιόνων
    plot([x0, x1], [y0, y1], [color, '-'], 'LineWidth', 3); hold on;
    plot([x1, x2], [y1, y2], [color, '-'], 'LineWidth', 3);
    plot([x2, x3], [y2, y3], [color, '-'], 'LineWidth', 3);

    % Σχεδίαση αρθρώσεων
    plot(x0, y0, 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'k');
    plot(x1, y1, 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'k');
    plot(x2, y2, 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'k');
end