function plot_voxel(x, y, z, color, alpha_val)
% Draws a 1x1x1 floating 3D cube occupying [x, x+1] x [y, y+1] x [z, z+1]
verts = [
    x,   y,   z;
    x+1, y,   z;
    x+1, y+1, z;
    x,   y+1, z;
    x,   y,   z+1;
    x+1, y,   z+1;
    x+1, y+1, z+1;
    x,   y+1, z+1
    ];

faces = [
    1 2 3 4; % Bottom
    5 6 7 8; % Top
    1 2 6 5; % Front
    2 3 7 6; % Right
    3 4 8 7; % Back
    4 1 5 8  % Left
    ];

patch('Vertices', verts, 'Faces', faces, ...
    'FaceColor', color, ...
    'FaceAlpha', alpha_val, ...
    'EdgeColor', color * 0.5, ...
    'LineWidth', 1.0);
end