% Define a line segment [x, y] start and end
lineStart = [0, 0];
lineEnd   = [100, 100];

% Define a square: center [x, y] and side length
squareCenter = [50, 50];
sideLength   = 20;

% Call the function
isCrossing = lineCrossesSquare(lineStart, lineEnd, squareCenter, sideLength);

% Display result
if isCrossing
    disp('The line crosses the square.');
else
    disp('The line does NOT cross the square.');
end

% Optional: visualize the result
figure; hold on;
plot([lineStart(1), lineEnd(1)], [lineStart(2), lineEnd(2)], 'b-', 'LineWidth', 2);

% Draw the square using its corners
squareX = squareCenter(1) - sideLength/2;
squareY = squareCenter(2) - sideLength/2;
rectangle('Position', [squareX, squareY, sideLength, sideLength], 'EdgeColor', 'r');

plot(squareCenter(1), squareCenter(2), 'r+', 'MarkerSize', 10);
legend('Line', 'Square');
axis equal; grid on;
title(sprintf('Crossing: %d', isCrossing));