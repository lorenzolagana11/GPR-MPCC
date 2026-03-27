function localPlotRoadBoundaries(ax, rb)
%WORLD.PRIVATE.LOCALPLOTROADBOUNDARIES  Disegna i bordi strada su 'ax'.
    if isempty(rb), return; end
    if iscell(rb)
        for i = 1:numel(rb)
            R = rb{i}; if isempty(R), continue; end
            plot(ax, R(:,1), R(:,2), '-', 'Color',[0.2 0.2 0.2], 'LineWidth',1, 'HandleVisibility','off');
        end
    else
        isn = any(isnan(rb),2);
        idx = [0; find(isn); size(rb,1)+1];
        for k = 1:numel(idx)-1
            a = idx(k)+1; b = idx(k+1)-1;
            if b > a
                seg = rb(a:b,:);
                plot(ax, seg(:,1), seg(:,2), '-', 'Color',[0.2 0.2 0.2], 'LineWidth',1, 'HandleVisibility','off');
            end
        end
    end
end
