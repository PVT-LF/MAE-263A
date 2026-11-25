function [x0,y0,z0] = calcForward( theta1,  theta2,  theta3,e, m, lower, upper) 
%forward kinematics: (theta1, theta2, theta3) -> (x0, y0, z0)
%input angles in degrees, have consistant units for robot geometry
  t = (m-e).*tand(30)./2;

  y1 = -(t + upper.*cosd(theta1));
  z1 = -upper.*sind(theta1);

  y2 = (t + upper.*cosd(theta2)).*sind(30);
  x2 = y2.*tand(60);
  z2 = -upper.*sind(theta2);

  y3 = (t + upper.*cosd(theta3)).*sind(30);
  x3 = -y3.*tand(60);
  z3 = -upper.*sind(theta3);

  dnm = (y2-y1).*x3-(y3-y1).*x2;

  w1 = y1.*y1 + z1.*z1;
  w2 = x2.*x2 + y2.*y2 + z2.*z2;
  w3 = x3.*x3 + y3.*y3 + z3.*z3;
 
 % x = (a1*z + b1)/dnm
  a1 = (z2-z1).*(y3-y1)-(z3-z1).*(y2-y1);
  b1 = -((w2-w1).*(y3-y1)-(w3-w1).*(y2-y1))./2.0;

 % y = (a2.*z + b2)./dnm;
  a2 = -(z2-z1).*x3+(z3-z1).*x2;
  b2 = ((w2-w1).*x3 - (w3-w1).*x2)./2.0;

 % a.*z^2 + b.*z + c = 0
  a = a1.*a1 + a2.*a2 + dnm.*dnm;
  b = 2.*(a1.*b1 + a2.*(b2-y1.*dnm) - z1.*dnm.*dnm);
  c = (b2-y1.*dnm).*(b2-y1.*dnm) + b1.*b1 + dnm.*dnm.*(z1.*z1 - lower.*lower);

 % discriminant
  d = b.^2-4.*a.*c;
 if (d < 0)  % non-existing point
    fprintf('no real sol')

 end
 z0 = -0.5.*(b+sqrt(d))./a;
 x0 = (a1.*z0 + b1)./dnm;
 y0 = (a2.*z0 + b2)./dnm;
 
 end