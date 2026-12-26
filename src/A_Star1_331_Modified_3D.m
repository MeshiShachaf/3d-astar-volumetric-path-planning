%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% A* ALGORITHM Demo
% Interactive A* search demo
% 04-26-2005
%   Copyright 2009-2010 The MathWorks, Inc.
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
close all; clear

% Mode change
% Note: you may have to clear the entire workspace sometimes
% 1 = Euclidean Distance
% 2 = Manhattan Distance
% 3 = Frenet Distance Version 1  with persist
% 4 = Frenet Distance version 2

mode = 2;

%DEFINE THE 3-D MAP ARRAY
MAX_X=6;
MAX_Y=6;
MAX_Z=6;
MAX_VAL=6;
%This array stores the coordinates of the map and the 
%Objects in each coordinate
MAP=2*(ones(MAX_X,MAX_Y,MAX_Z));

% Obtain Obstacle, Target and Robot Position
% Initialize the MAP with input values
j=0;
figure;
axis([1 MAX_X+1 1 MAX_Y+1 1 MAX_Z+1])
view(3); %set camera to 3D view
box on;
hold on;
%Draw faint floating 3D gridlines throughout the interior volume
grid_color = [0.4 0.4 0.4 0.12]; % Light gray (change to [0.7 0.7 0.7] if too faint)

% Lines parallel to X-axis
for y = 1:MAX_Y+1
    for z = 1:MAX_Z+1
        plot3([1 MAX_X+1], [y y], [z z], '-', 'Color', grid_color, 'LineWidth', 0.5);
    end
end

% Lines parallel to Y-axis
for x = 1:MAX_X+1
    for z = 1:MAX_Z+1
        plot3([x x], [1 MAX_Y+1], [z z], '-', 'Color', grid_color, 'LineWidth', 0.5);
    end
end

% Lines parallel to Z-axis
for x = 1:MAX_X+1
    for y = 1:MAX_Y+1
        plot3([x x], [y y], [1 MAX_Z+1], '-', 'Color', grid_color, 'LineWidth', 0.5);
    end
end
xlabel('X'); ylabel('Y'); zlabel('Z');
% n=0;%Number of Obstacles

% --- SET TARGET POSITION ---
% (ginput does not support 3D Z-coordinates, so define or prompt via input)
xTarget = 6;
yTarget = 6;
zTarget = 6;
% Or interactive command-line prompt:
% coords = input('Enter Target [x y z]: ');
% xTarget = coords(1); yTarget = coords(2); zTarget = coords(3);

MAP(xTarget, yTarget, zTarget) = 0;
plot_voxel(xTarget, yTarget, zTarget, [0.15 0.75 0.25], 0.75);
text(xTarget+0.5, yTarget+.5, zTarget+1.2, 'Target','FontWeight', 'bold', 'HorizontalAlignment', 'center');

% --- SET OBSTACLES ---
% Example: Define a list of [x, y, z] obstacle coordinates
obstacles = get_obstacles(); % loads the [x,y,z] obstacles from get_obstacles.m

for idx = 1:size(obstacles, 1)
    ox = obstacles(idx, 1);
    oy = obstacles(idx, 2);
    oz = obstacles(idx, 3);
    MAP(ox, oy, oz) = -1;
    plot_voxel(ox, oy, oz, [0.85 0.2 0.2], 0.45);
end

% --- 3. SET START (VEHICLE) POSITION ---
xStart = 1;
yStart = 1;
zStart = 1;

MAP(xStart, yStart, zStart) = 1;
plot_voxel(xStart, yStart, zStart, [0.2 0.45 0.9], 0.75);
text(xStart + 0.5, yStart + 0.5, zStart + 1.2, 'Start', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%LISTS USED FOR ALGORITHM
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%OPEN LIST STRUCTURE
%--------------------------------------------------------------------------
%IS ON LIST 1/0 |X val |Y val |Parent X val |Parent Y val |h(n) |g(n)|f(n)|
%--------------------------------------------------------------------------
OPEN=[];
%CLOSED LIST STRUCTURE
%--------------
%X val | Y val |
%--------------
% CLOSED=zeros(MAX_VAL,2);
CLOSED=[];

%Put all obstacles on the Closed list
k=1;%Dummy counter
for i=1:MAX_X
    for j=1:MAX_Y
        for m=1:MAX_Z
            if(MAP(i,j,m) == -1)
                CLOSED(k,1)=i; 
                CLOSED(k,2)=j; 
                CLOSED(k,3)=m;
                k=k+1;
            end
        end
    end
end
CLOSED_COUNT=size(CLOSED,1);
%set the starting node as the first node
xNode=xStart;
yNode=yStart;
zNode=zStart;
OPEN_COUNT=1;
path_cost=0;
goal_distance=distance_mod(xNode,yNode,zNode,xTarget,yTarget,zTarget, mode);
OPEN(OPEN_COUNT,:)=insert_open_mod(xNode,yNode,zNode,xNode,yNode,zNode,path_cost,goal_distance,goal_distance);
OPEN(OPEN_COUNT,1)=0;
CLOSED_COUNT=CLOSED_COUNT+1;
CLOSED(CLOSED_COUNT,1)=xNode;
CLOSED(CLOSED_COUNT,2)=yNode;
CLOSED(CLOSED_COUNT,3)=zNode;
NoPath=1;


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% START ALGORITHM
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%timing  input so to time the needed computation  length
tic;

while((xNode ~= xTarget || yNode ~= yTarget || zNode ~= zTarget) && NoPath == 1)
%  plot(xNode+.5,yNode+.5,'go');
 exp_array=expand_array_mod(xNode,yNode,zNode,path_cost,xTarget,yTarget,zTarget,CLOSED,MAX_X,MAX_Y,MAX_Z,mode);
 exp_count=size(exp_array,1);
 %UPDATE LIST OPEN WITH THE SUCCESSOR NODES
 %OPEN LIST FORMAT
 %--------------------------------------------------------------------------
 %IS ON LIST 1/0 |X val |Y val |Parent X val |Parent Y val |h(n) |g(n)|f(n)|
 %--------------------------------------------------------------------------
 %EXPANDED ARRAY FORMAT
 %--------------------------------
 %|X val |Y val ||h(n) |g(n)|f(n)|
 %--------------------------------
 for i=1:exp_count
    flag=0;
    for j=1:OPEN_COUNT
        if(exp_array(i,1) == OPEN(j,2) && exp_array(i,2) == OPEN(j,3) && exp_array(i,3) == OPEN(j,4))
            OPEN(j,10)=min(OPEN(j,10),exp_array(i,6)); %#ok<*SAGROW>
            % Shifted f(n) from col 8 to 10 (in OPEN) and col 5 to 6 (in exp_array)
            if OPEN(j,10)== exp_array(i,6)
                %UPDATE PARENTS,gn,hn
                OPEN(j,5)=xNode;
                OPEN(j,6)=yNode;
                OPEN(j,7)=zNode;

                % UPDATE hn and gn (shifted to cols 8 & 9 in OPEN, cols 4 & 5 in exp_array)
                OPEN(j,8)=exp_array(i,4);
                OPEN(j,9)=exp_array(i,5);
            end %End of minimum fn check
            flag=1;
        end %End of node check
%         if flag == 1
%             break;
    end %End of j for
    if flag == 0
        OPEN_COUNT = OPEN_COUNT + 1;
        % Added Z (exp_array(i,3)) and zNode, and shifted cost columns to 4, 5, 6
        OPEN(OPEN_COUNT,:) = insert_open_mod(exp_array(i,1), exp_array(i,2), exp_array(i,3), xNode, yNode, zNode, exp_array(i,4), exp_array(i,5), exp_array(i,6));
    end %End of insert new element into the OPEN list
 end %End of i for

 %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
 %END OF WHILE LOOP
 %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

 %Find out the node with the smallest fn 
  index_min_node = min_fn_mod(OPEN,OPEN_COUNT,xTarget,yTarget,zTarget);
  if (index_min_node ~= -1)    
   %Set xNode and yNode to the node with minimum fn
   xNode=OPEN(index_min_node,2);
   yNode=OPEN(index_min_node,3);
   zNode=OPEN(index_min_node,4);
   path_cost=OPEN(index_min_node,8);%Update the cost of reaching the parent node
  %Move the Node to list CLOSED
  CLOSED_COUNT=CLOSED_COUNT+1;
  CLOSED(CLOSED_COUNT,1)=xNode;
  CLOSED(CLOSED_COUNT,2)=yNode;
  CLOSED(CLOSED_COUNT,3)=zNode;
  OPEN(index_min_node,1)=0;
  else
      %No path exists to the Target!!
      NoPath=0;%Exits the loop!
  end %End of index_min_node check
end %End of While Loop


%Once algorithm has run The optimal path is generated by starting of at the
%last node(if it is the target node) and then identifying its parent node
%until it reaches the start node.This is the optimal path

i=size(CLOSED,1);
Optimal_path=[];
xval=CLOSED(i,1);
yval=CLOSED(i,2);
zval=CLOSED(i,3);
i=1;
Optimal_path(i,1)=xval;
Optimal_path(i,2)=yval;
Optimal_path(i,3)=zval;
i=i+1;

if ( (xval == xTarget) && (yval == yTarget) && (zval == zTarget))
    inode=0;
   %Traverse OPEN and determine the parent nodes
   parent_x=OPEN(node_index_mod(OPEN,xval,yval,zval),5);%node_index returns the index of the node
   parent_y=OPEN(node_index_mod(OPEN,xval,yval,zval),6);
   parent_z=OPEN(node_index_mod(OPEN,xval,yval,zval),7);
   
   while( parent_x ~= xStart || parent_y ~= yStart || parent_z ~= zStart)
           Optimal_path(i,1) = parent_x;
           Optimal_path(i,2) = parent_y;
           Optimal_path(i,3) = parent_z;
           %Get the grandparents:-)
           inode=node_index_mod(OPEN,parent_x,parent_y,parent_z);
           parent_x=OPEN(inode,5);%node_index returns the index of the node
           parent_y=OPEN(inode,6);
           parent_z=OPEN(inode,7);
           i=i+1;
   end
   % ADDED: Include the Start block center so the path doesn't stop 1 step short
   Optimal_path(i,1) = xStart;
   Optimal_path(i,2) = yStart;
   Optimal_path(i,3) = zStart;
 %ind  the timer  for  processing time
 elapsed_time = toc; % Processing time in seconds  
 j=size(Optimal_path,1);
 %Plot the Optimal Path!
 p=plot3(Optimal_path(j,1)+.5,Optimal_path(j,2)+.5,Optimal_path(j,3)+.5,'bo');
 j=j-1;
 for i=j:-1:1
  pause(.25);
  set(p,'XData',Optimal_path(i,1)+.5,'YData',Optimal_path(i,2)+.5,'ZData',Optimal_path(i,3)+.5);
 drawnow ;
 end
 % make the line thicker to make it more visible
 plot3(Optimal_path(:,1)+.5,Optimal_path(:,2)+.5,Optimal_path(:,3)+.5, 'b-', 'LineWidth', 2.5);
else
 pause(1);
 h=msgbox('Sorry, No path exists to the Target!','warn');
 uiwait(h,5);
end

%% --- QUANTITATIVE METRICS OUTPUT ---
% 1. Nodes Evaluated (Computational Load)
num_obstacles = size(obstacles, 1);
nodes_visited = size(CLOSED, 1) - num_obstacles; % Exclude static obstacle entries
total_open_nodes = OPEN_COUNT;

% 2. Path Length & Step Count
ordered_path = flipud(Optimal_path); % Flip from Start -> Target
step_diffs = diff(ordered_path);     % Direction vector for each move
total_steps = size(step_diffs, 1);
true_path_length = sum(sqrt(sum(step_diffs.^2, 2))); % Sum of Euclidean step lengths

% 3. Number of Bends (Direction Changes)
num_bends = 0;
for s = 2:size(step_diffs, 1)
    if ~isequal(step_diffs(s, :), step_diffs(s-1, :))
        num_bends = num_bends + 1;
    end
end

% Print clean summary to Command Window
fprintf('\n=== 3D A* SIMULATION METRICS ===\n');
fprintf('Processing Time:        %.4f seconds\n', elapsed_time);
fprintf('Nodes Visited (CLOSED): %d voxels\n', nodes_visited);
fprintf('Nodes Generated (OPEN): %d voxels\n', total_open_nodes);
fprintf('Total Path Steps:       %d steps\n', total_steps);
fprintf('Total Euclidean Length: %.2f units\n', true_path_length);
fprintf('Number of Bends/Turns:  %d direction changes\n', num_bends);
