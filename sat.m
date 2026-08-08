function y = sat(x, phi)
    y = zeros(size(x));

    for i = 1:length(x)

        if abs(x(i)) <= phi
            y(i) = x(i)/phi;
        else
            y(i) = sign(x(i));
        end

    end
end