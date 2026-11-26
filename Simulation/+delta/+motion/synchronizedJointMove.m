function profile = synchronizedJointMove( ...
    q0,q1,vLimit,aLimit)

D = abs(q1-q0);

active = D>1e-12;

if ~any(active)

    profile = delta.motion.trapezoidProfile(0,1,1);
    return;
end

sSpeed = min( ...
    vLimit(active)./D(active));

sAccel = min( ...
    aLimit(active)./D(active));

profile = delta.motion.trapezoidProfile( ...
    1,sSpeed,sAccel);

end
