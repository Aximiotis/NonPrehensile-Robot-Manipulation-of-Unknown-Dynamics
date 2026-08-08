function d = vector(f1,f2,s1_prev,s2_prev,w1,w2,mk,s1,s2,tau)
    
    H = [w1*f1^2+w2,w1*f1*f2;w1*f1*f2,w1*f2^2+w2];
    g = -[w1*f1*tau+w2*s1_prev;w1*f2*tau+w2*s2_prev];
    d = -(H+mk*eye(2))^(-1)*(H*[s1;s2]+g);
end