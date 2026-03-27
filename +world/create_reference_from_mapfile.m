%before merge it was plt_reference_from_mapfile
function [XY_ref, s_ref, ax] = create_reference_from_mapfile(mapFcnName, wanted, ds,offset_vector)
% Costruisce/plotta la reference e la SOVRAPPONE alla mappa del toolbox
% sullo STESSO axes (niente finestre separate).
%
% INPUT
%   mapFcnName : string, nome della funzione .m che definisce la mappa
%   wanted     : cell array di nomi di tratti/strade da concatenare
%   ds         : passo di campionamento lungo s (default 1.0)
%
% OUTPUT
%   XY_ref : [Nx2] punti (x,y) della reference ricampionata
%   s_ref  : [Nx1] ascissa curvilinea associata ai punti di XY_ref
%   ax     : handle degli axes usati per il plot

    if nargin < 3, ds = 0.5; end
    if nargin < 2 || isempty(wanted)
        error('Specifica "wanted": cell array coi nomi strada da unire.');
    end


    %--- trova il file mappa e ricava i road centers nominati
    mfilePath = which(mapFcnName);
    assert(~isempty(mfilePath), 'Impossibile trovare %s.m sul path.', mapFcnName);

    name2XY = world.get_roadcenters_from_mapfile(mfilePath, wanted,offset_vector);

    %--- crea figura/axes unici
    figName = sprintf('Mappa + Reference (stesso plot): %s', mapFcnName);
    hFig = figure('Name', figName, 'NumberTitle','off');
    ax = axes('Parent', hFig);
    hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
    xlabel(ax,'X [m]'); ylabel(ax,'Y [m]');

    %=== (A) DISEGNO MAPPA DEL TOOLBOX SUGLI STESSI AXES (no plot(scn)) ===
    usedToolboxMap = false;
    scn = localBuildScenarioOnly(mapFcnName);
    if ~isempty(scn)
        try
            % Disegna i bordi strada sul NOSTRO axes
            rb = roadBoundaries(scn); % può tornare cell array o matrice con NaN
            localPlotRoadBoundaries(ax, rb);
            usedToolboxMap = true;
            title(ax, sprintf('Mappa toolbox + reference — %s', mapFcnName), 'Interpreter','none');
        catch ME
            warning('Disegno roadBoundaries fallito: %s. Fallback ai road centers.', ME.message);
        end
    end

    %=== (B) FALLBACK: road centers in grigio chiaro sullo stesso axes ===
    if ~usedToolboxMap
        keysAll = name2XY.keys;
        for i = 1:numel(keysAll)
            XY = name2XY(keysAll{i});
            if isempty(XY), continue; end
            plot(ax, XY(:,1), XY(:,2), '.', 'Color',[.75 .75 .75], 'HandleVisibility','off');
        end
        title(ax, sprintf('Estratto da %s.m (fallback senza drivingScenario)', mapFcnName), 'Interpreter','none');
    end

    %=== CONCATENAZIONE ORDINATA DEI TRATTI RICHIESTI ===
    XY_all = [];
    for k = 1:numel(wanted)
        nm = wanted{k};
        if ~isKey(name2XY, nm)
            warning('Nome "%s" non trovato nel file mappa.', nm);
            continue
        end
        seg = name2XY(nm);

        if ~isempty(XY_all) && ~isempty(seg)
            lastIdx = find(all(~isnan(XY_all),2), 1, 'last');
            lastPt  = XY_all(lastIdx,:);
            d_head  = hypot(seg(1,1)-lastPt(1), seg(1,2)-lastPt(2));
            d_tail  = hypot(seg(end,1)-lastPt(1), seg(end,2)-lastPt(2));
            if d_tail < d_head, seg = flipud(seg); end
            if all(~isnan(lastPt)) && all(~isnan(seg(1,:))) && norm(seg(1,:) - lastPt) < 1e-9
                seg = seg(2:end,:);
            end
        end
        XY_all = [XY_all; seg]; %#ok<AGROW>
    end

    if isempty(XY_all)
        error('Nessun punto raccolto: controlla i nomi in "wanted".');
    end

    %=== RESAMPLING CURVILINEO ===
    valid  = all(~isnan(XY_all),2);
    XY_seq = XY_all(valid,:);
    d      = hypot(diff(XY_seq(:,1)), diff(XY_seq(:,2)));%Calcola la distanza fra i road centers
    s_raw  = [0; cumsum(d)]; % somma cumulativamente per ottenere la distanza totale
    s_ref  = (0:ds:s_raw(end)).'; %campiona a intervalli di un metro la distanza totale, crea s
    size(s_raw)

    size(s_ref)
    XY_ref = [interp1(s_raw, XY_seq(:,1), s_ref, 'pchip'), ...
              interp1(s_raw, XY_seq(:,2), s_ref, 'pchip')];
    size(XY_ref)


    %=== DERIVATE W.R.T. s, HEADING, FRENET FRAME, CURVATURA ==================
    Xr = XY_ref(:,1);
    Yr = XY_ref(:,2);

    % Derivate rispetto a s (s_ref è uniforme)
    dx_ds   = gradient(Xr, s_ref);
    dy_ds   = gradient(Yr, s_ref);
    d2x_ds2 = gradient(dx_ds, s_ref);
    d2y_ds2 = gradient(dy_ds, s_ref);

    % Heading/orientamento della strada (rad)
    phi_ref = atan2(dy_ds, dx_ds);

    % Versori tangente e normale
    t_hat = [cos(phi_ref), sin(phi_ref)];        % N×2
    n_hat = [-sin(phi_ref), cos(phi_ref)];       % N×2
    
    % Curvatura (signed)
    kappa = (dx_ds .* d2y_ds2 - dy_ds .* d2x_ds2) ./ max((dx_ds.^2 + dy_ds.^2).^(3/2), 1e-12);
    


    %=== OVERLAY TRAIETTORIA SUGLI STESSI AXES ===
    h = plot(ax, XY_ref(:,1), XY_ref(:,2), 'r-', 'LineWidth', 2, 'DisplayName','Reference');
    uistack(h, 'top');
    legend(ax, 'Location','bestoutside');

    %--- limiti
    if ~isempty(XY_ref)
        pad = 10;
        xmin = min(XY_ref(:,1)) - pad; xmax = max(XY_ref(:,1)) + pad;
        ymin = min(XY_ref(:,2)) - pad; ymax = max(XY_ref(:,2)) + pad;
        try
            xlim(ax, [-3000 3000]); ylim(ax, [-1200 800]);
        catch
        end
    end

    outdir = fullfile(pwd, 'cfg');
    if ~exist(outdir, 'dir'), mkdir(outdir); end
    
    reference_centerline = struct( ...
        'XY',   XY_ref, ...          % [N×2]
        's',    s_ref,  ...          % [N×1]
        'ds',   ds,     ...          % scalare
        'phi',  phi_ref, ...         % [N×1] heading (rad)
        't',    t_hat,   ...         % [N×2] versore tangente
        'n',    n_hat,   ...         % [N×2] versore normale
        'kappa',kappa    ...         % [N×1] curvatura
    );
    
    save(fullfile(outdir, 'reference_centerline.mat'), 'reference_centerline');
end


%=========================================================================%
% Subfunzione: costruisce SOLO lo scenario dal file mappa. Se fallisce, [].
%=========================================================================%
function scn = localBuildScenarioOnly(mapFcnName)
    scn = [];
    try
        f = str2func(mapFcnName);
        tmp = feval(f); % nessun argomento
        if isa(tmp, 'drivingScenario')
            scn = tmp;
        elseif iscell(tmp) && ~isempty(tmp) && isa(tmp{1}, 'drivingScenario')
            scn = tmp{1};
        elseif isstruct(tmp) && isfield(tmp, 'scenario') && isa(tmp.scenario, 'drivingScenario')
            scn = tmp.scenario;
        else
            try
                [scn1, ~] = feval(f);
                if isa(scn1, 'drivingScenario'), scn = scn1; end
            catch
            end
        end
    catch
    end
end

%=========================================================================%
% Subfunzione: disegna i bordi strada su 'ax' da roadBoundaries(scn)
% Supporta sia matrice (con NaN separatori) sia cell array di segmenti.
%=========================================================================%
function localPlotRoadBoundaries(ax, rb)
    if isempty(rb), return; end
    if iscell(rb)
        for i = 1:numel(rb)
            R = rb{i};
            if isempty(R), continue; end
            plot(ax, R(:,1), R(:,2), '-', 'Color', [0.2 0.2 0.2], 'LineWidth', 1, 'HandleVisibility','off');
        end
    else
        % matrice con NaN come separatori
        isn = any(isnan(rb),2);
        idx = [0; find(isn); size(rb,1)+1];
        for k = 1:numel(idx)-1
            a = idx(k)+1; b = idx(k+1)-1;
            if b > a
                seg = rb(a:b, :);
                plot(ax, seg(:,1), seg(:,2), '-', 'Color', [0.2 0.2 0.2], 'LineWidth', 1, 'HandleVisibility','off');
            end
        end
    end
end
