% Define a line segment [x, y] start and end
lineStart = [0, 0];
lineEnd   = [100, 100];

% Define a circle: center [x, y] and radius
circleCenter = [50, 50];
circleRadius = 15;

% Call the function
isCrossing = lineCrossCircle(lineStart, lineEnd, circleCenter, circleRadius);

% Display result
if isCrossing
    disp('The line crosses the circle.');
else
    disp('The line does NOT cross the circle.');
end

% Optional: visualize the result
figure; hold on;
plot([lineStart(1), lineEnd(1)], [lineStart(2), lineEnd(2)], 'b-', 'LineWidth', 2);
theta = linspace(0, 2*pi, 100);
plot(circleCenter(1) + circleRadius*cos(theta), circleCenter(2) + circleRadius*sin(theta), 'r-');
plot(circleCenter(1), circleCenter(2), 'r+', 'MarkerSize', 10);
legend('Line', 'Circle');
axis equal; grid on;
title(sprintf('Crossing: %d', isCrossing));