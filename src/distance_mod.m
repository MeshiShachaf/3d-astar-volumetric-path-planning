function dist = distance_mod(x1,y1,z1,x2,y2,z2,mode)
%This function calculates the distance between any two cartesian 
%coordinates using Euclidean, Manhattan, or 3D Frenet distance..
% Original  Copyright 2009-2010 The MathWorks, Inc.

switch mode
    case 1
        % Euclidean Distance
        dist=sqrt((x1-x2)^2 + (y1-y2)^2 + (z1-z2)^2 );
        
    case 2    
        % Manhattan Distance
        dist= abs(x1-x2)+abs(y1-y2)+abs(z1-z2);

    case 3
        % Frenet Distance Version 1  with persist    
        persistent refPath s_ref N_vec B_vec
        
        % Initialize reference curve and Frenet frames once on first call
        if isempty(refPath)
            % Define your 3D reference path (N x 3 waypoints)
            % Example: Smooth 3D curve connecting start to goal
            t = linspace(0, 1, 100)';
            refPath = [1 + 12*t, 1 + 12*sin(t*pi/2), 1 + 9*t]; 
        
            % Cumulative arc length (s)
            diffs = diff(refPath, 1, 1);
            s_ref = [0; cumsum(sqrt(sum(diffs.^2, 2)))];
        
            % Tangent (T), Normal (N), and Binormal (B) unit vectors
            T_vec = [gradient(refPath(:,1), s_ref), ...
                gradient(refPath(:,2), s_ref), ...
                gradient(refPath(:,3), s_ref)];
            T_vec = T_vec ./ vecnorm(T_vec, 2, 2);
        
            dT = [gradient(T_vec(:,1), s_ref), ...
                gradient(T_vec(:,2), s_ref), ...
                gradient(T_vec(:,3), s_ref)];
            norm_dT = vecnorm(dT, 2, 2);
        
            N_vec = zeros(size(T_vec));
            for i = 1:size(T_vec, 1)
                if norm_dT(i) > 1e-8
                    N_vec(i, :) = dT(i, :) / norm_dT(i);
                elseif i > 1
                    N_vec(i, :) = N_vec(i-1, :);
                else
                    [~, minIdx] = min(abs(T_vec(i, :)));
                    refV = zeros(1, 3); refV(minIdx) = 1;
                    N_vec(i, :) = cross(T_vec(i, :), refV);
                    N_vec(i, :) = N_vec(i, :) / norm(N_vec(i, :));
                end
            end
            B_vec = cross(T_vec, N_vec, 2);
        end    
        % Project Point 1 (x1, y1, z1) onto reference curve
        p1 = [x1, y1, z1];
        [~, idx1] = min(sum((refPath - p1).^2, 2));
        s1  = s_ref(idx1);
        dN1 = dot(p1 - refPath(idx1, :), N_vec(idx1, :));
        dB1 = dot(p1 - refPath(idx1, :), B_vec(idx1, :));
        
        % Project Point 2 (x2, y2, z2) onto reference curve
        p2 = [x2, y2, z2];
        [~, idx2] = min(sum((refPath - p2).^2, 2));
        s2  = s_ref(idx2);
        dN2 = dot(p2 - refPath(idx2, :), N_vec(idx2, :));
        dB2 = dot(p2 - refPath(idx2, :), B_vec(idx2, :));
        
        % Weighted Frenet distance (w_s = longitudinal weight, w_d = lateral weight)
        w_s = 1.0;
        w_d = 1.5;
        dist = w_s * abs(s2 - s1) + w_d * sqrt((dN2 - dN1)^2 + (dB2 - dB1)^2);
        %closing the gap will finish the comment block

   case 4    
        % Frenet Distance version 2            
        
        t = linspace(0, 1, 30)';
        refPath = [1 + 12*t, 1 + 12*sin(t*pi/2), 1 + 9*t];
        
        % Arc length (s)
        diffs = diff(refPath, 1, 1);
        s_ref = [0; cumsum(sqrt(sum(diffs.^2, 2)))];
        
        % Tangent (T), Normal (N), Binormal (B)
        T_vec = [gradient(refPath(:,1), s_ref), ...
            gradient(refPath(:,2), s_ref), ...
            gradient(refPath(:,3), s_ref)];
        T_vec = T_vec ./ vecnorm(T_vec, 2, 2);
        
        dT = [gradient(T_vec(:,1), s_ref), ...
            gradient(T_vec(:,2), s_ref), ...
            gradient(T_vec(:,3), s_ref)];
        norm_dT = vecnorm(dT, 2, 2);
        
        N_vec = zeros(size(T_vec));
        for i = 1:size(T_vec, 1)
            if norm_dT(i) > 1e-8
                N_vec(i, :) = dT(i, :) / norm_dT(i);
            elseif i > 1
                N_vec(i, :) = N_vec(i-1, :);
            else
                [~, minIdx] = min(abs(T_vec(i, :)));
                refV = zeros(1, 3); refV(minIdx) = 1;
                N_vec(i, :) = cross(T_vec(i, :), refV);
                N_vec(i, :) = N_vec(i, :) / norm(N_vec(i, :));
            end
        end
        B_vec = cross(T_vec, N_vec, 2);
        
        % Project Point 1 and Point 2
        p1 = [x1, y1, z1];
        [~, idx1] = min(sum((refPath - p1).^2, 2));
        s1  = s_ref(idx1);
        dN1 = dot(p1 - refPath(idx1, :), N_vec(idx1, :));
        dB1 = dot(p1 - refPath(idx1, :), B_vec(idx1, :));
        
        p2 = [x2, y2, z2];
        [~, idx2] = min(sum((refPath - p2).^2, 2));
        s2  = s_ref(idx2);
        dN2 = dot(p2 - refPath(idx2, :), N_vec(idx2, :));
        dB2 = dot(p2 - refPath(idx2, :), B_vec(idx2, :));
        
        w_s = 1.0;
        w_d = 1.5;
        dist = w_s * abs(s2 - s1) + w_d * sqrt((dN2 - dN1)^2 + (dB2 - dB1)^2);        
end





