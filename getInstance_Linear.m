function [x_d,y_d,theta_d,x_dotd,y_dotd,theta_dotd,x_ddotd,y_ddotd,theta_ddotd] = getInstance_Linear(t)

    tf = 8;

    x_start = 0;
    y_start = 0;

    x_end = -0.4;
    y_end = 0.2;

    a0_x = x_start;
    a1_x = 0;
    a2_x = 0;
    a3_x = 10*(x_end - x_start) / tf^3;
    a4_x = -15*(x_end - x_start) / tf^4;
    a5_x = 6*(x_end - x_start) / tf^5;

    % Συντελεστές για το Y
    a0_y = y_start;
    a1_y = 0;
    a2_y = 0;
    a3_y = 10*(y_end - y_start) / tf^3;
    a4_y = -15*(y_end - y_start) / tf^4;
    a5_y = 6*(y_end - y_start) / tf^5;

    % Υπολογισμός τροχιάς (θέση, ταχύτητα, επιτάχυνση)
    x_d      = a0_x + a1_x*t + a2_x*t^2 + a3_x*t^3 + a4_x*t^4 + a5_x*t^5;
    x_dotd  = a1_x + 2*a2_x*t + 3*a3_x*t^2 + 4*a4_x*t^3 + 5*a5_x*t^4;
    x_ddotd = 2*a2_x + 6*a3_x*t + 12*a4_x*t^2 + 20*a5_x*t^3;

    y_d      = a0_y + a1_y*t + a2_y*t^2 + a3_y*t^3 + a4_y*t.^4 + a5_y*t^5;
    y_dotd  = a1_y + 2*a2_y*t + 3*a3_y*t^2 + 4*a4_y*t^3 + 5*a5_y*t^4;
    y_ddotd = 2*a2_y + 6*a3_y*t + 12*a4_y*t^2 + 20*a5_y*t^3;



    theta_start = 0;
    theta_end = pi/6;

    s_poly = 10*(t/tf)^3 - 15*(t/tf)^4 + 6*(t/tf)^5;
    ds_poly = (30*(t/tf)^2 - 60*(t/tf)^3 + 30*(t/tf)^4)/tf;
    dds_poly = (60*(t/tf) - 180*(t/tf)^2 + 120*(t/tf)^3)/(tf^2);

    theta_d = theta_start + (theta_end - theta_start)*s_poly;
    theta_dotd = (theta_end - theta_start)*ds_poly;
    theta_ddotd = (theta_end - theta_start)*dds_poly;
end