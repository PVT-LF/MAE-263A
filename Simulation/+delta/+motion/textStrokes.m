function paths = textStrokes(writingText,W,H,T,gap)
% Return one polyline per continuous pen-down stroke.
if ~(isstring(writingText) || (ischar(writingText) && isrow(writingText)))
    error('Delta:InvalidWritingText','Writing text must be one line of 1–5 characters.');
end
writingText = upper(strip(string(writingText),'both',' '));
if ~isscalar(writingText) || ismissing(writingText) || ...
        strlength(writingText) < 1 || strlength(writingText) > 5 || ...
        ~isempty(regexp(char(writingText),'[^A-Z0-9 ]','once'))
    error('Delta:InvalidWritingText','Use 1–5 letters, digits, or spaces on a single line.');
end

if writingText == "UCLA"
    paths = uclaOutlines(W,H,T,gap);
    return;
end

assert(T < min(W,H)/2,'Stroke thickness must be less than half the letter width and height.');
letters = char(writingText);
paths = {};
for k = 1:numel(letters)
    if letters(k) == ' '
        continue;
    end
    % Inset the centerlines by half the thickness so the outline stays
    % within its original character cell.
    radius = T/2;
    cellSize = [W-T H-T];
    points = glyph(letters(k),cellSize).*cellSize + radius;
    breaks = [0; find(isnan(points(:,1))); size(points,1)+1];
    shape = polyshape;
    for j = 1:numel(breaks)-1
        stroke = points(breaks(j)+1:breaks(j+1)-1,:);
        shape = union(shape,polybuffer(stroke,'lines',radius));
    end

    % Trace each outer boundary and each enclosed hole as its own contour.
    for j = 1:shape.NumRegions + shape.NumHoles
        [x,y] = boundary(shape,j);
        paths{end+1,1} = [x,y] + [(k-1)*(W+gap) 0];
    end
end
end

function paths = uclaOutlines(W,H,T,gap)
% Keep the original hollow UCLA outline and its geometry constraints.
assert(H >= W/2,'Height must be at least half of width.');
assert(T < min(W/2,H/2),'Stroke thickness is too large.');
paths = cell(5,1);

% ------------------------------------------------------------
% U: outer and inner rounded boundaries
% ------------------------------------------------------------

R = W/2;

aOuter = linspace(pi,2*pi,120)';
aInner = linspace(0,-pi,120)';

outerU = [ ...
    R+R*cos(aOuter), ...
    R+R*sin(aOuter)];

innerU = [ ...
    R+(R-T)*cos(aInner), ...
    R+(R-T)*sin(aInner)];

paths{1} = [
    0,   H;
    0,   R;
    outerU;
    W,   H;
    W-T, H;
    W-T, R;
    innerU;
    T,   H;
    0,   H
];

% ------------------------------------------------------------
% C: outer and inner elliptical boundaries
% ------------------------------------------------------------

x0 = W+gap;

cx = x0+W/2;
cy = H/2;

a = linspace(pi/4,7*pi/4,220)';

outerC = [ ...
    cx+(W/2)*cos(a), ...
    cy+(H/2)*sin(a)];

innerC = [ ...
    cx+(W/2-T)*cos(flipud(a)), ...
    cy+(H/2-T)*sin(flipud(a))];

paths{2} = [ ...
    outerC;
    innerC;
    outerC(1,:)
];

% ------------------------------------------------------------
% L: block letter outline
% ------------------------------------------------------------

x0 = 2*(W+gap);

paths{3} = [
    x0,     0;
    x0,     H;
    x0+T,   H;
    x0+T,   T;
    x0+W,   T;
    x0+W,   0;
    x0,     0
];

% ------------------------------------------------------------
% A: outer and inner contours
% Original thickness and clearance rules preserved
% ------------------------------------------------------------

x0 = 3*(W+gap);

xTopLeft = 22*W/60;
xTopRight = W-xTopLeft;

s = xTopLeft/H;

offset = T*sqrt(1+s^2);

yBarBottom = 23*H/90;
yHoleBottom = yBarBottom+T;

xLegBottom = offset;
xLegAtBar = offset+s*yBarBottom;

yHoleTop = (W/2-offset)/s;

topClearance = H-yHoleTop;
minClearance = 0.6*T;

assert(topClearance >= minClearance, ...
    ['A letter error: Top clearance is ', ...
     'less than 0.6 times stroke thickness.']);

assert(yHoleTop > yHoleBottom, ...
    'Thickness is too large for the A hole.');

assert(xLegAtBar < W/2, ...
    'Thickness is too large for A legs.');

xHoleLeft = offset+s*yHoleBottom;
xHoleRight = W-xHoleLeft;

% Outer contour
paths{4} = [
    x0,                  0;
    x0+xTopLeft,         H;
    x0+xTopRight,        H;
    x0+W,                0;
    x0+W-xLegBottom,     0;
    x0+W-xLegAtBar,      yBarBottom;
    x0+xLegAtBar,        yBarBottom;
    x0+xLegBottom,       0;
    x0,                  0
];

% Inner triangular hole
paths{5} = [
    x0+W/2,             yHoleTop;
    x0+xHoleLeft,       yHoleBottom;
    x0+xHoleRight,      yHoleBottom;
    x0+W/2,             yHoleTop
];
end

function points = glyph(letter,cellSize)
% Coordinates span a unit-width, unit-height character cell.
% A NaN row separates strokes that require a pen lift.
switch letter
    case 'A'
        points = [0 0; .5 1; 1 0; NaN NaN; .23 .45; .77 .45];
    case 'B'
        points = [0 0; 0 1; NaN NaN;
            bezier([0 1; 1.15 1; 1.15 .52; 0 .52]); NaN NaN;
            bezier([0 .52; 1.28 .52; 1.28 0; 0 0])];
    case 'C'
        points = oval([.5 .5],[.5 .5],48,312);
    case 'D'
        points = [0 0; bezier([0 1; .69 1; 1 .88; 1 .5;
            1 .12; .69 0; 0 0])];
    case 'E'
        points = [1 1; 0 1; 0 0; 1 0; NaN NaN; 0 .5; .78 .5];
    case 'F'
        points = [1 1; 0 1; 0 0; NaN NaN; 0 .5; .78 .5];
    case 'G'
        points = [oval([.5 .5],[.5 .5],48,330); .933 .48; .52 .48];
    case 'H'
        points = [0 0; 0 1; NaN NaN; 1 0; 1 1; NaN NaN; 0 .5; 1 .5];
    case 'I'
        points = [.1 1; .9 1; NaN NaN; .5 1; .5 0; NaN NaN; .1 0; .9 0];
    case 'J'
        points = [.25 1; 1 1; NaN NaN; .8 1;
            bezier([.8 .4; .8 .10; .66 0; .4 0; .14 0; 0 .10; 0 .28])];
    case 'K'
        points = [0 0; 0 1; NaN NaN; 1 1; 0 .45; 1 0];
    case 'L'
        points = [0 1; 0 0; 1 0];
    case 'M'
        points = [0 0; 0 1; .5 .43; 1 1; 1 0];
    case 'N'
        points = [0 0; 0 1; 1 0; 1 1];
    case 'O'
        points = oval([.5 .5],[.5 .5],0,360);
    case 'P'
        points = [0 0; bezier([0 1; .70 1; 1 1; 1 .74;
            1 .48; .70 .48; 0 .48])];
    case 'Q'
        points = [glyph('O',cellSize); NaN NaN; .57 .31; 1 0];
    case 'R'
        points = [glyph('P',cellSize); NaN NaN; .51 .48; 1 0];
    case 'S'
        points = bezier([.97 .87; .78 .96; .66 1; .48 1;
            .17 1; .03 .91; .03 .76; .03 .58; .48 .53; .73 .44;
            .94 .36; .99 .28; .99 .20; .99 .06; .75 0; .52 0;
            .29 0; .10 .06; 0 .16]);
    case 'T'
        points = [0 1; 1 1; NaN NaN; .5 1; .5 0];
    case 'U'
        % Use a semicircle in physical units when the letter cell is tall enough.
        depth = min(cellSize(1)/(2*cellSize(2)),.8);
        points = [0 1; oval([.5 depth],[.5 depth],180,360); 1 1];
    case 'V'
        points = [0 1; .5 0; 1 1];
    case 'W'
        points = [0 1; .22 0; .5 .62; .78 0; 1 1];
    case 'X'
        points = [0 1; 1 0; NaN NaN; 0 0; 1 1];
    case 'Y'
        points = [0 1; .5 .50; 1 1; NaN NaN; .5 .50; .5 0];
    case 'Z'
        points = [0 1; 1 1; 0 0; 1 0];
    case '0'
        points = [glyph('O',cellSize); NaN NaN; .1464 .1464; .8536 .8536];
    case '1'
        points = [.23 .73; .55 1; .55 0; NaN NaN; .19 0; .88 0];
    case '2'
        points = [bezier([0 .76; .06 .91; .23 1; .49 1;
            .82 1; 1 .91; 1 .74; 1 .53; .37 .23; 0 0]); 1 0];
    case '3'
        points = bezier([0 .91; .24 1; .42 1; .62 1;
            .84 1; .98 .90; .98 .76; .98 .61; .73 .51; .37 .51;
            .73 .51; 1 .42; 1 .25; 1 .08; .79 0; .55 0;
            .29 0; .09 .06; 0 .14]);
    case '4'
        points = [.74 0; .74 1; 0 .34; 1 .34];
    case '5'
        points = [1 1; .06 1; .06 .51;
            bezier([.06 .51; .20 .56; .37 .58; .56 .58;
            .87 .58; 1 .46; 1 .30; 1 .10; .78 0; .48 0;
            .25 0; .09 .06; 0 .17])];
    case '6'
        points = [bezier([.91 .88; .77 .97; .63 1; .48 1;
            .17 1; 0 .78; 0 .26]);
            oval([.5 .26],[.5 .26],180,540)];
    case '7'
        points = [0 1; 1 1; .28 0];
    case '8'
        points = [oval([.5 .75],[.44 .25],0,360); NaN NaN;
            oval([.5 .25],[.5 .25],0,360)];
    case '9'
        points = 1 - glyph('6',cellSize);
end
end

function points = oval(center,radii,startAngle,endAngle)
% Keep arc geometry defined by its center, radii and angle range.
count = ceil(abs(endAngle-startAngle)/3)+1;
angle = linspace(startAngle,endAngle,count).';
points = center + [cosd(angle),sind(angle)].*radii;
end

function points = bezier(controls)
% Sample each cubic for the polygon offset and the trajectory planner.
% Adjacent cubics share an endpoint. Save that point once.
t = linspace(0,1,33).';
u = 1-t;
weights = [u.^3, 3*u.^2.*t, 3*u.*t.^2, t.^3];
points = controls(1,:);
for start = 1:3:size(controls,1)-3
    segment = weights*controls(start:start+3,:);
    points = [points; segment(2:end,:)];
end
end
