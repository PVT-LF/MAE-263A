function profile = trapezoidProfile( ...
    distance,vMax,aMax)

assert(distance>=0 && ...
       vMax>0 && aMax>0, ...
       'Invalid motion profile limits.');

profile.D = distance;
profile.a = aMax;

if distance<1e-12

    profile.vPeak = 0;
    profile.tAcc = 0;
    profile.tCruise = 0;
    profile.dAcc = 0;
    profile.totalTime = 0;

    return;
end

dAccAtVMax = vMax^2/(2*aMax);

if 2*dAccAtVMax<=distance

    % Trapezoidal profile
    profile.vPeak = vMax;

    profile.tAcc = vMax/aMax;

    profile.dAcc = dAccAtVMax;

    profile.tCruise = ...
        (distance-2*dAccAtVMax)/vMax;

else

    % Triangular profile
    profile.vPeak = sqrt(distance*aMax);

    profile.tAcc = profile.vPeak/aMax;

    profile.dAcc = distance/2;

    profile.tCruise = 0;
end

profile.totalTime = ...
    2*profile.tAcc+profile.tCruise;

end
