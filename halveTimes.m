function halveTimes(finalTimeVar)
% halveTimes Halves all time variables in the base workspace.
%
% INPUT:
%   finalTimeVar (string) - name of the last time variable (e.g., 't6')
%                           used to recompute timeVec.
%
% The function halves all scalar numeric variables starting with 't'
% (except 'dt'), overwriting them in the base workspace.
% If 'timeVec' exists, it is recomputed with the updated times.

    vars = evalin('base','whos'); % get all variables in base workspace
    for k = 1:length(vars)
        name = vars(k).name;
        if startsWith(name, 't') && ~strcmp(name, 'dt')
            val = evalin('base', name);
            if isnumeric(val) && isscalar(val)
                assignin('base', name, val/2);
            end
        end
    end

    % recompute timeVec if it exists
    if evalin('base', 'exist(''timeVec'', ''var'')')
        tEnd = evalin('base', finalTimeVar);
        dt   = evalin('base','dt');
        assignin('base','timeVec', 0+dt:dt:tEnd);
    end
end