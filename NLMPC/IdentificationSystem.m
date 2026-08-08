function [x_hat_next,a_hat_next,b_hat_next] = IdentificationSystem(x,x_hat,u,params,Ts,fr,a_hat,b_hat,gamma1,gamma2,alpha)

w  = params(3);
h  = params(4);

X = x(1); Y = x(2); theta = x(3);
X_hat = x_hat(1); Y_hat = x_hat(2); theta_hat = x_hat(3);

dx_hat = x(4)+alpha(1)*(X-X_hat); dy_hat = x(5)+alpha(2)*(Y-Y_hat); dth_hat = x(6)+alpha(3)*(theta-theta_hat);

p1x = u(1);
p2y = u(2);
f1 = u(3);
f2 = u(4);

p1y = Y - h/2;
p2x = X + w/2;

ddx_hat = -a_hat*sin(theta)*f1 ...
      -a_hat*cos(theta)*f2 ...
      +a_hat*fr(1)+alpha(4)*(x(4)-x_hat(4));

ddy_hat = a_hat*cos(theta)*f1 ...
      -a_hat*sin(theta)*f2 ...
      +a_hat*fr(2)+alpha(5)*(x(5)-x_hat(5));

tau1 = sin(theta)*(p1y - Y)*f1 + cos(theta)*(p1x - X)*f1;
tau2 = cos(theta)*(Y - p2y)*f2 - sin(theta)*(p2x - X)*f2;

ddth_hat = b_hat*(tau1 + tau2)+b_hat*fr(3)+alpha(6)*(x(6)-x_hat(6));

da_hat = gamma1*(-sin(theta)*f1-cos(theta)*f2+cos(theta)*f1-sin(theta)*f2);
db_hat = gamma2*(tau1+tau2);

x_hat_next = x_hat + Ts*[dx_hat; dy_hat; dth_hat; ddx_hat; ddy_hat; ddth_hat];
a_hat_next = a_hat + Ts*da_hat;
b_hat_next = b_hat + Ts*db_hat;
end