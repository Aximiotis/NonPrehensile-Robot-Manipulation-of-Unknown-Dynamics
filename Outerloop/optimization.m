f1 = readmatrix("f1.dat");
f2 = readmatrix("f2.dat");
tau = readmatrix("tau.dat");

s1_0 = 0;
s2_0 = 0;

weights = [50,1];

s1 = zeros(length(f1),1);
s2 = zeros(length(f1),1);


error  = zeros(length(f1),1);

error(1) = f1(1)*s1(1)+f2(1)*s2(1)-tau(1);

for i = 2:length(f1)

    for j = 1:3
        gamma = 1/j;
        d = vector(f1(i),f2(i),s1(i-1),s2(i-1),weights(1),weights(2),0.001,s1(i),s2(i),tau(i));
        if s1(i) < -0.5
            s1(i) = -0.5;
        end
        if s1(i) > 0.5
            s1(i) = 0.5;
        end
        if s1(i)<=0.5 && s1(i)>=-0.5
            s1(i) = s1(i) +gamma*d(1);
        end

        if s2(i) < -0.5
            s2(i) = -0.5;
        end
        if s2(i) > 0.5
            s2(i) = 0.5;
        end
        if s2(i)<=0.5 && s2(i)>=-0.5
            s2(i) = s2(i) +gamma*d(2);
        end



    end

    error(i) = f1(i)*s1(i)+f2(i)*s2(i)-tau(i);

end

t = 1:length(f1);


figure();
plot(t,error,LineWidth = 2);
title("Force allocation error");
xlabel('time (ms)');
ylabel('error');
grid on;


figure();
plot(t,s1,LineWidth = 2);
title("Force allocation error");
xlabel('time (ms)');
ylabel('s1');
grid on;

figure();
plot(t,s2,LineWidth = 2);
title("Force allocation error");
xlabel('time (ms)');
ylabel('s2');
grid on;


function d = vector(f1,f2,s1_prev,s2_prev,w1,w2,mk,s1,s2,tau)
    
    H = [w1*f1^2+w2,w1*f1*f2;w1*f1*f2,w1*f2^2+w2];
    g = -[w1*f1*tau+w2*s1_prev;w1*f2*tau+w2*s2_prev];
    d = -(H+mk*eye(2))^(-1)*(H*[s1;s2]+g);
end

function J = ObjectiveFunction(f1,f2,tau,s1,s2,s1_prev,s2_prev,w1,w2)
    
    J = (0.5)*w1*(f1*s1+f2*s2-tau)^2 + 0.5*w2*(s1-s1_prev)^2+0.5*w2*(s2-s2_prev)^2; 
end