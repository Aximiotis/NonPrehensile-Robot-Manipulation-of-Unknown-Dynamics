function C = computeCoriolis(q, qdot, m1, m2, m3, l1, l2, l3)
    
    dq1 = qdot(1);
    dq2 = qdot(2);
    dq3 = qdot(3);
    
    s2 = sin(q(2));
    s3 = sin(q(3));
    s23 = sin(q(2) + q(3));


    k1 = (m2 + 2*m3) * l1 * l2;
    k2 = m3 * l1 * l3;
    k3 = m3 * l2 * l3;

    C = zeros(3,3);

    C(1,1) = -0.5*(k1*s2 + k2*s23)*dq2 - 0.5*(k3*s3 + k2*s23)*dq3;
    C(1,2) = -0.5*(k1*s2 + k2*s23)*(dq1 + dq2) - 0.5*(k3*s3 + k2*s23)*dq3;
    C(1,3) = -0.5*(k3*s3 + k2*s23)*(dq1 + dq2 + dq3);

    C(2,1) = 0.5*(k1*s2 + k2*s23)*dq1 - 0.5*k3*s3*dq3;
    C(2,2) = -0.5*k3*s3*dq3;
    C(2,3) = -0.5*k3*s3*(dq1 + dq2 + dq3);

    C(3,1) = 0.5*(k3*s3 + k2*s23)*dq1 + 0.5*k3*s3*dq2;
    C(3,2) = 0.5*k3*s3*(dq1 + dq2);
    C(3,3) = 0;
end