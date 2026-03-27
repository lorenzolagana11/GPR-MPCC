% =========================================================================
% WORLD — MINI API (reference, Frenet, proiezioni, spacing)
% =========================================================================
% Requisiti:
%   - Cartella +world/ sul path MATLAB (addpath / Set Path)
%   - File implementati:
%       world.generate_reference_from_map
%       world.plot_reference
%       world.get_roadcenters_from_mapfile
%       world.frenet_from_reference
%       world.project_point_on_reference
%       world.spacing_along_path
%   - (Opzionali, in +world/private): localBuildScenarioOnly, localPlotRoadBoundaries
%
% Convenzioni:
%   - 'wanted' è un cell array di nomi strada/segmento (ordine = concatenazione)
%   - 'offset_vector' è un vettore [1×numel(wanted)] in metri (offset laterale per tratto)
%   - 'ds' è il passo di ricampionamento lungo l'ascissa curvilinea (m)
%   - Le "normali" seguono la convenzione: a sinistra = verso positivo di n_hat
% =========================================================================


%% ------------------------------------------------------------------------
%  0) QUICKSTART — End-to-end in 5 righe
% -------------------------------------------------------------------------
mapFcnName   = 'myScenarioFcn';                    % nome della funzione mappa (sul path)
wanted       = {'Tratto_A','Tratto_B','Tratto_C'}; % ordine di concatenazione
offsets      = [0.0, +3.5, -3.5];                  % m per corsia/tua scelta
ds           = 0.5;                                % m (più piccolo = più denso)

ref = world.generate_reference_from_map(mapFcnName, wanted, ds, offsets);
world.plot_reference(mapFcnName, ref);

% Ora ref ha: ref.XY [N×2], ref.s [N×1], ref.ds, ref.phi [N×1], ref.t [N×2], ref.n [N×2], ref.kappa [N×1]


%% ------------------------------------------------------------------------
%  1) world.generate_reference_from_map
% -------------------------------------------------------------------------
% Scopo:
%   Costruisce la reference curvilinea a partire dalla mappa DSD:
%     - estrae i road centers per i nomi in 'wanted'
%     - applica eventuali offset per tratto (laterale)
%     - concatena in ordine, corregge orientamenti e giunzioni
%     - ricampiona lungo l'ascissa curvilinea con passo 'ds'
%     - calcola heading phi(s), frame di Frenet t_hat,n_hat e curvatura kappa(s)
%     - salva cfg/reference_centerline.mat (struct 'ref')
%
% Firma:
%   ref = world.generate_reference_from_map(mapFcnName, wanted, ds, offset_vector)
%
% Input:
%   mapFcnName   : string, nome funzione mappa (es. 'cityMap01')
%   wanted       : 1×K cellstr, nomi tratti/strade (ordine di concatenazione)
%   ds           : double, arch lenght s (m)
%   offset_vector: 1×K double, offset laterale per ciascun tratto (m)
%
% Output (struct 'ref'):
%   ref.XY    : [N×2] punti della reference (x,y)
%   ref.s     : [N×1] ascissa curvilinea crescente (m)
%   ref.ds    : double, passo richiesto
%   ref.phi   : [N×1] heading strada (rad)
%   ref.t     : [N×2] versori tangenti
%   ref.n     : [N×2] versori normali
%   ref.kappa : [N×1] curvatura (signed)
%
% Esempio:
%   ref = world.generate_reference_from_map('myScenarioFcn', {'A','B'}, 1.0, [0 3.5]);


%% ------------------------------------------------------------------------
%  2) world.plot_reference
% -------------------------------------------------------------------------
% Scopo:
%   Plotta la reference (ref.XY) e, se disponibile, i bordi strada DSD sullo stesso axes.
%
% Firma:
%   ax = world.plot_reference(mapFcnName, ref)
%
% Input:
%   mapFcnName : string, funzione mappa (per roadBoundaries)
%   ref        : struct come ritornato da generate_reference_from_map
%
% Output:
%   ax         : handle degli axes su cui è stato disegnato
%
% Esempio:
%   ax = world.plot_reference('myScenarioFcn', ref);


%% ------------------------------------------------------------------------
%  3) world.get_roadcenters_from_mapfile
% -------------------------------------------------------------------------
% Scopo:
%   Parsifica il file .m di mappa DSD, estrae i roadCenters per i nomi in 'wanted' e
%   (se implementato) applica un offset laterale per tratto prima di restituire le polilinee.
%
% Firma:
%   name2XY = world.get_roadcenters_from_mapfile(mfilePath, wanted, offset_vector)
%
% Input:
%   mfilePath    : path completo della funzione mappa (which(mapFcnName))
%   wanted       : 1×K cellstr
%   offset_vector: 1×K double (m)
%
% Output:
%   name2XY      : containers.Map('char' -> [Ni×2] XY)
%
% Note:
%   - Se vuoi un offset "vero" laterale, calcolalo lungo la normale della polilinea (non Y+d).
%
% Esempio:
%   mfilePath = which('myScenarioFcn');
%   mp = world.get_roadcenters_from_mapfile(mfilePath, {'A','B'}, [0 3.5]);


%% ------------------------------------------------------------------------
%  4) world.frenet_from_reference
% -------------------------------------------------------------------------
% Scopo:
%   Dati XY(s), calcola heading phi(s), versori Frenet t_hat,n_hat e curvatura kappa(s).
%   Utile per ricalcolo/validazione o se carichi una reference già pronta.
%
% Firma:
%   [phi_ref, t_hat, n_hat, kappa] = world.frenet_from_reference(XY_ref, s_ref)
%
% Input:
%   XY_ref  : [N×2]
%   s_ref   : [N×1], ascissa curvilinea (crescente, uniforme o quasi)
%
% Output:
%   phi_ref : [N×1] (rad)
%   t_hat   : [N×2]
%   n_hat   : [N×2]
%   kappa   : [N×1]
%
% Esempio:
%   [phi,t,n,kappa] = world.frenet_from_reference(ref.XY, ref.s);


%% ------------------------------------------------------------------------
%  5) world.project_point_on_reference
% -------------------------------------------------------------------------
% Scopo:
%   Proietta un punto globale p=[x y] sulla reference per ottenere:
%     - s_star: posizione curvilinea del punto più vicino (nearest-sample)
%     - e_c   : contouring error (errore laterale firmato) rispetto a n_hat
%
% Firma:
%   [s_star, e_c, idx] = world.project_point_on_reference(p, XY_ref, s_ref, n_hat)
%
% Input:
%   p       : [1×2] punto (x,y) del veicolo
%   XY_ref  : [N×2]
%   s_ref   : [N×1]
%   n_hat   : [N×2]
%
% Output:
%   s_star  : double (m lungo reference)
%   e_c     : double (m, - a sinistra, + a destra)
%   idx     : indice del campione di reference più vicino (debug/uso interno)
%
% Esempio:
%   p = [120.3, 45.9];
%   [s_star, e_c] = world.project_point_on_reference(p, ref.XY, ref.s, ref.n);


%% ------------------------------------------------------------------------
%  6) world.spacing_along_path
% -------------------------------------------------------------------------
% Scopo:
%   Distanza longitudinale (curvilinea) tra due veicoli (leader, ego) sulla reference:
%     d_long = s_lead - s_ego
%   Ritorna anche e_c di entrambi.
%
% Firma:
%   [d_long, s_lead, s_ego, e_c_lead, e_c_ego] = world.spacing_along_path(p_lead, p_ego, ref)
%
% Input:
%   p_lead, p_ego : [1×2] punti globali
%   ref           : struct (XY, s, n, ...)
%
% Output:
%   d_long        : double (m)
%   s_lead, s_ego : double
%   e_c_lead, e_c_ego : double (m)
%
% Esempio:
%   [d_long, sL, sE, eL, eE] = world.spacing_along_path([130,50], [125,49], ref);


%% ------------------------------------------------------------------------
%  7) Test rapidi / sanity checks (consigliati)
% -------------------------------------------------------------------------
% Monotonia s
assert(all(diff(ref.s) > 0), 'ref.s non è strettamente crescente');

% Versori unitari e ortogonali
assert(max(abs(vecnorm(ref.t,2,2)-1)) < 1e-3, '||t|| != 1');
assert(max(abs(vecnorm(ref.n,2,2)-1)) < 1e-3, '||n|| != 1');
assert(max(abs(sum(ref.t.*ref.n,2)))   < 1e-3, 't ⟂ n violato');

% Proiezione coerente (sposta p di epsilon lungo n_hat ⇒ e_c cresce ≈ epsilon)
p0 = ref.XY(200,:); eps_m = 0.2;
[ s0, e0] = world.project_point_on_reference(p0, ref.XY, ref.s, ref.n);
[ s1, e1] = world.project_point_on_reference(p0 + eps_m*ref.n(200,:), ref.XY, ref.s, ref.n);
assert((e1 - e0) > 0.5*eps_m, 'e_c non cresce come atteso lungo n_hat');

% Fine mini-API
