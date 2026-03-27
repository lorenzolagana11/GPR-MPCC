function ax = plot_reference(mapFcnName, ref)
%WORLD.PLOT_REFERENCE  Plotta la reference e, se possibile, i bordi strada DSD.
    figName = sprintf('Mappa + Reference — %s', mapFcnName);
    hFig = figure('Name', figName, 'NumberTitle','off');
    ax = axes('Parent', hFig); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
    xlabel(ax,'X [m]'); ylabel(ax,'Y [m]');

    usedToolboxMap = false;
    %scn = world.private.localBuildScenarioOnly(mapFcnName);
    scn = localBuildScenarioOnly(mapFcnName);
    if ~isempty(scn)
        try
            rb = roadBoundaries(scn);
            %world.private.localPlotRoadBoundaries(ax, rb);
            localPlotRoadBoundaries(ax, rb);
            usedToolboxMap = true;
            title(ax, sprintf('Mappa toolbox + reference — %s', mapFcnName), 'Interpreter','none');
        catch ME
            warning('Disegno roadBoundaries fallito: %s. Fallback ai road centers.', ME.message);
        end
    end

    if ~usedToolboxMap
        title(ax, sprintf('Reference — %s (fallback senza drivingScenario)', mapFcnName), 'Interpreter','none');
    end

    h = plot(ax, ref.XY(:,1), ref.XY(:,2), 'r-', 'LineWidth', 2, 'DisplayName','Reference');
    uistack(h,'top'); legend(ax,'Location','bestoutside');
    title('Plot from plot_reference code')
end
