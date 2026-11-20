function q = solvePosition(P,e,m,lower,upper)

[a,b,c] = delta.kinematics.inverse( ...
    P(1),P(2),P(3), ...
    e,m,lower,upper);

q = [a b c];

end
