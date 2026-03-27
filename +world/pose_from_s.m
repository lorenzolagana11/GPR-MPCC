function [XYq, phiq, tq, nq, kappaq] = pose_from_s(ref, s_query)
% Interpola in s_query usando SOLO i 5 punti più vicini (o meno ai bordi).
% ref: struct con campi s[Nx1] crescente, XY[Nx2], phi[Nx1], (opz) kappa[Nx1]
% Ritorna: XYq[1x2], phiq[1x1], tq[1x2], nq[1x2], kappaq[1x1|[]]

    s_query = s_query(1);                       % scalare
    N = numel(ref.s);
    assert(N >= 2, 'ref.s deve avere almeno 2 campioni');
    assert(all(diff(ref.s) > 0), 'ref.s deve essere strettamente crescente');

    % --- trova indice del campione più vicino ---
    [~, idx0] = min(abs(ref.s - s_query));

    % --- finestra [idxL:idxR] di max 5 punti centrata su idx0 ---
    half = 2;                                   % 2 a sinistra + 2 a destra = 5 punti
    idxL = max(1, idx0 - half);
    idxR = min(N, idx0 + half);

    % se ai bordi non raggiungi 5 punti, prova ad allargare dall'altro lato
    need = 5 - (idxR - idxL + 1);
    if need > 0
        idxL = max(1, idxL - need);
        need = 5 - (idxR - idxL + 1);
        if need > 0
            idxR = min(N, idxR + need);
        end
    end

    s_seg   = ref.s(idxL:idxR);
    X_seg   = ref.XY(idxL:idxR,1);
    Y_seg   = ref.XY(idxL:idxR,2);
    phi_seg = ref.phi(idxL:idxR);

    % --- clamp s_query entro il segmento scelto (evita NaN oltre estremi locali) ---
    s_loc = min(max(s_query, s_seg(1)), s_seg(end));

    % --- interpola XY con PCHIP (shape-preserving) ---
    Xq = interp1(s_seg, X_seg, s_loc, 'pchip');
    Yq = interp1(s_seg, Y_seg, s_loc, 'pchip');
    XYq = [Xq, Yq];

    % --- phi: unwrap locale -> interp -> wrap in [-pi,pi) ---
    phi_unw  = unwrap(phi_seg(:));
    phiq_unw = interp1(s_seg, phi_unw, s_loc, 'pchip');
    phiq     = mod(phiq_unw + pi, 2*pi) - pi;

    % --- tangente e normale da phi (orto-normali) ---
    tq = [cos(phiq), sin(phiq)];
    nq = [sin(phiq), -cos(phiq)]; % pos a dx

    % --- kappa (se presente) sui 5 punti locali ---
    if isfield(ref,'kappa') && ~isempty(ref.kappa)
        kappaq = interp1(s_seg, ref.kappa(idxL:idxR), s_loc, 'pchip');
    else
        kappaq = [];
    end
end
