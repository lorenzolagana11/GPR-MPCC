function scn = localBuildScenarioOnly(mapFcnName)
%WORLD.PRIVATE.LOCALBUILDSCENARIOONLY  Restituisce drivingScenario se possibile.
    scn = [];
    try
        f = str2func(mapFcnName);
        tmp = feval(f);
        if isa(tmp,'drivingScenario')
            scn = tmp;
        elseif iscell(tmp) && ~isempty(tmp) && isa(tmp{1},'drivingScenario')
            scn = tmp{1};
        elseif isstruct(tmp) && isfield(tmp,'scenario') && isa(tmp.scenario,'drivingScenario')
            scn = tmp.scenario;
        else
            try
                [scn1, ~] = feval(f); if isa(scn1,'drivingScenario'), scn = scn1; end
            catch
            end
        end
    catch
    end
end
