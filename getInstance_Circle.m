function [x_d,y_d,theta_d,x_dotd,y_dotd,theta_dotd,x_ddotd,y_ddotd,theta_ddotd] = getInstance_Circle(t)
    R=0.7;
    omega = pi/30;

    x_d = R*cos(omega*t)-0.7;
    y_d = R*sin(omega*t);

    x_dotd = -R*omega*sin(omega*t);
    y_dotd = R*omega*cos(omega*t);

    x_ddotd = -R*omega^2*cos(omega*t);
    y_ddotd = -R*omega^2*sin(omega*t);



    theta_start = 0;          % αρχική γωνία (rad)
    theta_end   = pi/6;       % τελική γωνία (rad)
    T           = 10;        % συνολικός χρόνος (sec)

    %% Συντελεστές πολυωνύμου 5ου βαθμού
    a0 = theta_start;
    a1 = 0;
    a2 = 0;
    a3 = 10*(theta_end - theta_start) / T^3;
    a4 = -15*(theta_end - theta_start) / T^4;
    a5 = 6*(theta_end - theta_start) / T^5;


    %% Υπολογισμός τροχιάς και παραγώγων
    theta_d     = a0 + a1*t + a2*t^2 + a3*t^3 + a4*t^4 + a5*t^5;
    theta_dotd = a1 + 2*a2*t + 3*a3*t^2 + 4*a4*t^3 + 5*a5*t^4;
    theta_ddotd = 2*a2 + 6*a3*t + 12*a4*t^2 + 20*a5*t^3;
end
