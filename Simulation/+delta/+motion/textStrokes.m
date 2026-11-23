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
    points = glyph(letters(k)).*[W-T H-T] + radius;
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

function points = glyph(letter)
% Coordinates span a unit-width, unit-height character cell.
% A NaN row separates strokes that require a pen lift.
switch letter
    case 'A'
        points = [0 0; .5 1; 1 0; NaN NaN; .23 .45; .77 .45];
    case 'B'
        points = [0 0; 0 1; .65 1; .95 .86; .95 .65; .65 .51; 0 .51; .68 .51; 1 .38; 1 .15; .68 0; 0 0];
    case 'C'
        points = [1 .87; .78 1; .25 1; 0 .8; 0 .2; .25 0; .78 0; 1 .13];
    case 'D'
        points = [0 0; 0 1; .61 1; .88 .86; 1 .65; 1 .35; .88 .14; .61 0; 0 0];
    case 'E'
        points = [1 1; 0 1; 0 0; 1 0; NaN NaN; 0 .5; .78 .5];
    case 'F'
        points = [1 1; 0 1; 0 0; NaN NaN; 0 .5; .78 .5];
    case 'G'
        points = [1 .87; .78 1; .25 1; 0 .8; 0 .2; .25 0; .78 0; 1 .2; 1 .47; .55 .47];
    case 'H'
        points = [0 0; 0 1; NaN NaN; 1 0; 1 1; NaN NaN; 0 .5; 1 .5];
    case 'I'
        points = [.1 1; .9 1; NaN NaN; .5 1; .5 0; NaN NaN; .1 0; .9 0];
    case 'J'
        points = [.25 1; 1 1; NaN NaN; .8 1; .8 .19; .61 0; .2 0; 0 .18];
    case 'K'
        points = [0 0; 0 1; NaN NaN; 1 1; 0 .45; 1 0];
    case 'L'
        points = [0 1; 0 0; 1 0];
    case 'M'
        points = [0 0; 0 1; .5 .43; 1 1; 1 0];
    case 'N'
        points = [0 0; 0 1; 1 0; 1 1];
    case 'O'
        points = [.24 0; 0 .22; 0 .78; .24 1; .76 1; 1 .78; 1 .22; .76 0; .24 0];
    case 'P'
        points = [0 0; 0 1; .72 1; 1 .83; 1 .65; .72 .48; 0 .48];
    case 'Q'
        points = [glyph('O'); NaN NaN; .57 .31; 1 0];
    case 'R'
        points = [glyph('P'); NaN NaN; .51 .48; 1 0];
    case 'S'
        points = [1 .88; .78 1; .24 1; 0 .82; .14 .63; .82 .4; 1 .22; .76 0; .22 0; 0 .12];
    case 'T'
        points = [0 1; 1 1; NaN NaN; .5 1; .5 0];
    case 'U'
        points = [0 1; 0 .22; .22 0; .78 0; 1 .22; 1 1];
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
        points = [glyph('O'); NaN NaN; .12 .13; .88 .87];
    case '1'
        points = [.23 .73; .55 1; .55 0; NaN NaN; .19 0; .88 0];
    case '2'
        points = [0 .79; .24 1; .75 1; 1 .79; .9 .61; 0 0; 1 0];
    case '3'
        points = [0 .9; .23 1; .75 1; 1 .83; .91 .65; .65 .51; .38 .51; .65 .51; .96 .35; 1 .18; .75 0; .23 0; 0 .1];
    case '4'
        points = [.74 0; .74 1; 0 .34; 1 .34];
    case '5'
        points = [1 1; .07 1; .07 .53; .67 .53; 1 .36; 1 .2; .73 0; .21 0; 0 .12];
    case '6'
        points = [.92 .9; .7 1; .25 1; 0 .75; 0 .21; .24 0; .77 0; 1 .19; 1 .33; .77 .52; .25 .52; 0 .42];
    case '7'
        points = [0 1; 1 1; .28 0];
    case '8'
        points = [.24 .5; 0 .68; 0 .84; .24 1; .76 1; 1 .84; 1 .68; .76 .5; .24 .5; 0 .32; 0 .16; .24 0; .76 0; 1 .16; 1 .32; .76 .5];
    case '9'
        points = [1 .58; .75 .48; .23 .48; 0 .67; 0 .81; .23 1; .76 1; 1 .79; 1 .25; .75 0; .3 0; .08 .1];
end
end
