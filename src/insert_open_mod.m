function new_row = insert_open_mod(xval,yval,zval,parent_xval,parent_yval,parent_zval,hn,gn,fn)
%Function to Populate the OPEN LIST
%OPEN LIST FORMAT
%--------------------------------------------------------------------------
%IS ON LIST 1/0 |X val |Y val |Parent X val |Parent Y val |h(n) |g(n)|f(n)|
%-------------------------------------------------------------------------
%
%   Copyright 2009-2010 The MathWorks, Inc.
new_row = zeros(1, 10); % Pre-allocate 1x10 row vector
new_row(1, 1)  = 1;
new_row(1, 2)  = xval;
new_row(1, 3)  = yval;
new_row(1, 4)  = zval;        % Added Z coordinate
new_row(1, 5)  = parent_xval; % Shifted from 4 to 5
new_row(1, 6)  = parent_yval; % Shifted from 5 to 6
new_row(1, 7)  = parent_zval; % Added Parent Z coordinate
new_row(1, 8)  = hn;          % Shifted from 6 to 8
new_row(1, 9)  = gn;          % Shifted from 7 to 9
new_row(1, 10) = fn;          % Shifted from 8 to 10

end