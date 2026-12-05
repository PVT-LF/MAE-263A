function R = rotateZ(a)

R = [ ...
    cosd(a), -sind(a), 0;
    sind(a),  cosd(a), 0;
    0,        0,       1];

end
