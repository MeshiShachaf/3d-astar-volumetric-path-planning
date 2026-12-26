function obstacles = get_obstacles()
% Returns an N-by-3 matrix of [x, y, z] obstacle coordinates

% Example: A 3D wall with a gap and some floating blocks
% 3D Baffle Obstacle Course for a 6x6x6 grid
% Designed for Start = [1, 1, 1] and Target = [6, 6, 6]

% Wall 1: Low-to-mid barrier at X = 3 (blocks Y = 1..4, Z = 1..4)
% Forces path to go over (Z >= 5) or around the right (Y >= 5)
[w1_x, w1_y, w1_z] = meshgrid(3, 1:4, 1:4);

% Wall 2: Mid-to-high barrier at X = 5 (blocks Y = 3..6, Z = 3..6)
% Blocks the high/right route, forcing the path to weave back down/left
[w2_x, w2_y, w2_z] = meshgrid(5, 3:6, 3:6);

% Combine into a single N-by-3 list
obstacles = [
    w1_x(:), w1_y(:), w1_z(:);
    w2_x(:), w2_y(:), w2_z(:)
    ];
end