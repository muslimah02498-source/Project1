% Define a target coordinate to test [x, y]
targetCoordinates = [70, 55];

% Define a set of obstacles: each row is [x, y]
swarm_obs = [50, 50;
             80, 60;
             100, 100;
             120, 40];

% Call the function
closestCoordinates = findClosestObstacle(targetCoordinates, swarm_obs);

% Display result
disp('Closest obstacle to target:');
disp(closestCoordinates);