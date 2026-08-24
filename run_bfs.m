% Define grid resolution
gridStep = 5;

% Define environment size
envWidth  = 200;
envHeight = 200;

numRows = ceil(envHeight / gridStep);
numCols = ceil(envWidth  / gridStep);

% Initialize grid (values get overwritten inside breadthFirstSearch)
grid = ones(numRows, numCols);

% Start and end positions [x, y]
start_pos = [10, 10];
end_pos   = [150, 150];

% Obstacles: each row is [x, y]
obstacles = [50, 50;
             80, 60;
             100, 100;
             120, 40];

% Call the function
path = breadthFirstSearch(start_pos, end_pos, obstacles, grid, gridStep);

% Display result
disp(path);

% Optional: visualize the result
figure; hold on;
scatter(obstacles(:,1), obstacles(:,2), 60, 'k', 'filled'); % obstacles
plot(start_pos(1), start_pos(2), 'go', 'MarkerSize', 10, 'LineWidth', 2); % start
plot(end_pos(1), end_pos(2), 'ro', 'MarkerSize', 10, 'LineWidth', 2);     % end
if ~isempty(path)
    plot(path(:,1), path(:,2), 'b-', 'LineWidth', 2); % path
end
legend('Obstacles', 'Start', 'Goal', 'Path');
axis equal; grid on;