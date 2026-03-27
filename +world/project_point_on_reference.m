function [s_star, e_c, idx_nearest] = project_point_on_reference(p, XY_ref, s_ref, is_closed)
% Proietta p=[x y] sulla polilinea (XY_ref,s_ref) e restituisce:
%   s_star   : ascissa curvilinea continua del punto proiettato
%   e_c      : errore laterale con segno (positivo a destra della tangente)
%   idx_nearest : indice del nodo più vicino (solo informativo/compatibilità)
%
% Requisiti:
%   - s_ref è strettamente crescente e coerente con la polilinea (lunghezza d'arco cumulata)
%   - XY_ref è Nx2
%   - is_closed (bool) opzionale: se true, considera anche il segmento finale N->1 (wrap)
%WORLD.S_FROM_POSE 

    %lento e l'interpolazione nuova non coincide per forza con la curva ref
% Calcolo il punto piu vicino campionato a 0.5
% prendo quel punto e i 2 punti prima e i due punti dopo
% interpolo i punti fra loro e ricalcolo quale fra questi è piu vicino al punto assegnato e restituisco.
% Precisione al mm


    if nargin < 4, is_closed = false; end
    p = p(:).';  % 1x2

    % --- Costruisci lista segmenti ---
    N = size(XY_ref,1);
    if N < 2
        error('Serve almeno 2 punti nella reference.');
    end

    if is_closed
        A = XY_ref;
        B = XY_ref([2:N, 1], :);
        sA = s_ref;
        % sB: per l'ultimo segmento (N->1) fai wrap di s
        sB = [s_ref(2:end); s_ref(end) + (s_ref(2)-s_ref(1))]; % ipotesi passo medio per chiudere
    else
        A = XY_ref(1:end-1,:);
        B = XY_ref(2:end  ,:);
        sA = s_ref(1:end-1);
        sB = s_ref(2:end);
    end

    AB  = B - A;
    den = sum(AB.^2, 2);
    valid = den > eps;              % elimina segmenti degeneri
    A  = A(valid,:);  B  = B(valid,:);
    AB = AB(valid,:); sA = sA(valid); sB = sB(valid); den = den(valid);

    % --- Proiezione p su ciascun segmento ---
    AP = p - A;                                 % broadcast riga
    t  = sum(AP.*AB, 2) ./ den;                 % parametro lungo il segmento
    t  = max(0, min(1, t));                     % clamp 0..1
    Pproj = A + t.*AB;                          % punti proiettati
    d2    = sum((Pproj - p).^2, 2);             % distanza al quadrato

    % --- Scegli il segmento migliore ---
    [~, k] = min(d2);

    % --- s continuo ---
    ds_seg = sB(k) - sA(k);
    s_star = sA(k) + t(k)*ds_seg;

    % Se percorso chiuso, riporta s_star in [s_ref(1), s_ref(end)]:
    if is_closed
        smin = s_ref(1); smax = s_ref(end);
        Ltot = smax - smin;
        % normalizza e riporta nell'intervallo base
        s_star = smin + mod(s_star - smin, Ltot);
    end

    % --- errore laterale con segno usando la tangente del segmento ---
    t_seg = AB(k,:);  t_norm = hypot(t_seg(1), t_seg(2));
    if t_norm < eps
        % fallback: nessuna direzione affidabile, errore non segnato
        e_c = sign(0) * sqrt(d2(k));
    else
        t_hat = t_seg / t_norm;                 % tangente unitaria
        dvec  = p - Pproj(k,:);                 % vettore dalla proiezione al punto
        % cross2D(t_hat, dvec) = t_x*d_y - t_y*d_x
        e_c_sx = t_hat(1)*dvec(2) - t_hat(2)*dvec(1);%normale a sx
        e_c = -t_hat(1)*dvec(2) + t_hat(2)*dvec(1);
    end

    % --- indice del nodo più vicino (solo per compatibilità col codice esistente) ---
    [~, idx_nearest] = min(sum((XY_ref - p).^2, 2));
end
