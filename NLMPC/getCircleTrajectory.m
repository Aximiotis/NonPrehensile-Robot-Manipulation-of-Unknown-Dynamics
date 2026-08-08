function [x_ref,y_ref,x_refdot,y_refdot,theta_ref,theta_refdot,x_refddot,y_refddot,theta_refddot] = getCircleTrajectory(T,R,angle,Ts,theta_angle) 
t = 0:Ts:T; 
A = [ 1, 0, 0, 0, 0, 0; 
    0, 1, 0, 0, 0, 0; 
    0, 0, 2, 0, 0, 0; 
    1, T, T^2, T^3, T^4, T^5;
    0, 1, 2*T, 3*T^2, 4*T^3, 5*T^4; 
    0, 0, 2, 6*T, 12*T^2, 12*T^3;]; 
b = [0;0;0;angle;0;0]; b_theta = [0;0;0;theta_angle;0;0]; 
coeff = A \ b; 
s = coeff(1)+coeff(2)*t+coeff(3)*t.^2+coeff(4)*t.^3+coeff(5)*t.^4+coeff(6)*t.^5; 
s_dot = coeff(2)+2*coeff(3)*t+3*coeff(4)*t.^2+4*coeff(5)*t.^3+5*coeff(6)*t.^4; 
s_ddot = 2*coeff(3)+6*coeff(4)*t+12*coeff(5)*t.^2+20*coeff(6)*t.^3; 
coeff2 = A \ b_theta; 
theta_ref = coeff2(1)+coeff2(2)*t+coeff2(3)*t.^2+coeff2(4)*t.^3+coeff2(5)*t.^4+coeff2(6)*t.^5; 
theta_refdot = coeff2(2)+2*coeff2(3)*t+3*coeff2(4)*t.^2+4*coeff2(5)*t.^3+5*coeff2(6)*t.^4; 
theta_refddot = 2*coeff2(3)+6*coeff2(4)*t+12*coeff2(5)*t.^2+20*coeff2(6)*t.^3; 
x_ref = R*cos(s); 
y_ref = R*sin(s);
x_refdot = (-R*sin(s).*s_dot); 
y_refdot = R*cos(s).*s_dot; 
x_refddot = (-R*cos(s).*s_dot-R*sin(s).*s_ddot); 
y_refddot = R*cos(s).*s_ddot-R*sin(s).*s_dot;

end