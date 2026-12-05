function [s,v,a] = evaluateProfile(profile,t)

if profile.D<1e-12 || t<=0

    s = 0;
    v = 0;
    a = 0;

elseif t>=profile.totalTime

    s = profile.D;
    v = 0;
    a = 0;

elseif t<profile.tAcc

    a = profile.a;

    v = a*t;

    s = 0.5*a*t^2;

elseif t<profile.tAcc+profile.tCruise

    a = 0;

    v = profile.vPeak;

    s = profile.dAcc+ ...
        v*(t-profile.tAcc);

else

    td = ...
        t-profile.tAcc-profile.tCruise;

    a = -profile.a;

    v = profile.vPeak-profile.a*td;

    s = profile.dAcc + ...
        profile.vPeak*profile.tCruise + ...
        profile.vPeak*td-0.5*profile.a*td^2;
end

s = min(profile.D,max(0,s));

end
