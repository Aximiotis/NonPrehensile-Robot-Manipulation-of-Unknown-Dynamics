function draw_body(x, y, theta, l, w, color)
    % Ορισμός γωνιών του ορθογωνίου στο τοπικό σύστημα
    corners = [ l/2,  w/2;
                l/2, -w/2;
               -l/2, -w/2;
               -l/2,  w/2]';

    % Πίνακας στροφής
    R = [cos(theta), -sin(theta);
         sin(theta),  cos(theta)];

    % Μετασχηματισμός στο παγκόσμιο σύστημα
    body = R * corners;
    body_x = x + body(1,:);
    body_y = y + body(2,:);

    % Σχεδίαση ορθογωνίου
    patch(body_x, body_y, color, 'FaceAlpha', 0.3, 'EdgeColor', color, 'LineWidth', 2);
end
