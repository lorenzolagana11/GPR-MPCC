function reference_centerline = generate_reference_from_map(mapFcnName, wanted, ds, offset_vector)
%WORLD.GENERATE_REFERENCE_FROM_MAP  Genera la reference curvilinea dalla mappa DSD.
% ref campi: XY[Nx2], s[Nx1], ds, phi[Nx1], t[Nx2], n[Nx2], kappa[Nx1]

    if nargin < 3 || isempty(ds), ds = 0.5; end
    assert(~isempty(wanted),'Specifica "wanted"');

    %--- file mappa
    mfilePath = which(mapFcnName);
    assert(~isempty(mfilePath), 'Impossibile trovare %s.m sul path.', mapFcnName);

    %--- road centers (già con eventuali offset per tratto)
    name2XY = world.get_roadcenters_from_mapfile(mfilePath, wanted, offset_vector);

    %--- concatena i tratti 
    XY_all = [];
    for k = 1:numel(wanted)
        nm = wanted{k};
        if ~isKey(name2XY, nm)
            warning('Nome "%s" non trovato nel file mappa.', nm);
            continue;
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
    assert(~isempty(XY_all), 'Nessun punto raccolto: controlla i nomi in "wanted".');

    %--- resampling curvilineo
    % s_tmp = linspace(0, 1, 1000); % parametro normale (0–1)
    % X_spline = interp1(linspace(0,1,length(XY_all)), XY_all(:,1), s_tmp, 'pchip').';
    % Y_spline = interp1(linspace(0,1,length(XY_all)), XY_all(:,2), s_tmp, 'pchip').';
    % %faccio l'interpolazione dei punti x,y con s_tmp punti totali, per
    % %avere una traiettoria molto precisa della strada
    % d_fine = hypot(diff(X_spline(:,1)), diff(Y_spline(:,1)));
    % s_fine = [0; cumsum(d_fine)]
    % %L_true = s_fine(end)

    %variante per calcolo della lunghezza senza interpolazione fra i Roadcenters
    d      = hypot(diff(XY_all(:,1)), diff(XY_all(:,2)));
    s_raw  = [0; cumsum(d)];
    L = s_raw(end); 
    % non cambia quasi nulla, aggiungi piu roadcenters per piu qualità soprattutto nei tratti curvi

    %interpola uniformemente la curva-> genera traiettoria con s discreto a
    %grandi passi 
    s_ref  = (0:ds:s_raw(end)).';
    XY_ref = [interp1(s_raw, XY_all(:,1), s_ref, 'pchip'), ...
              interp1(s_raw, XY_all(:,2), s_ref, 'pchip')];
    %valori noti di s, tutte x|y, valori campionati si s, pchip=metodo di inetrpolazione

    %--- Frenet + curvatura
    [phi_ref, t_hat, n_hat, kappa] = world.frenet_from_reference(XY_ref, s_ref);

    %--- pack e salva
    reference_centerline = struct( ...
        'XY',   XY_ref, ...          % [N×2]
        's',    s_ref,  ...          % [N×1]
        'ds',   ds,     ...          % scalare
        'phi',  phi_ref, ...         % [N×1] heading (rad)
        't',    t_hat,   ...         % [N×2] versore tangente
        'n',    n_hat,   ...         % [N×2] versore normale
        'kappa',kappa    ...         % [N×1] curvatura
    );
    

    outdir = fullfile(pwd, 'cfg');
    if ~exist(outdir,'dir'), mkdir(outdir); end
    save(fullfile(outdir,'reference_centerline.mat'),'reference_centerline');
end
