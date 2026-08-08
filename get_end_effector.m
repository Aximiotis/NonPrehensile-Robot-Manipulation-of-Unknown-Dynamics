function [x, y] = get_end_effector(base_x, base_y, q, l1, l2, l3)
    x = base_x + l1*cos(q(1)) + l2*cos(q(1)+q(2)) + l3*cos(q(1)+q(2)+q(3));
    y = base_y + l1*sin(q(1)) + l2*sin(q(1)+q(2)) + l3*sin(q(1)+q(2)+q(3));
end