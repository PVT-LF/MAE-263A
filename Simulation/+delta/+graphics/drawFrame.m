function drawFrame(handles,origin,basis,lengthMm)
for axisIndex = 1:3
    delta.graphics.drawSegment(handles(axisIndex),origin,origin + lengthMm*basis(:,axisIndex));
end
end
