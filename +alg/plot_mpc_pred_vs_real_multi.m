function plot_mpc_pred_vs_real_multi(out, Nm, idx_start, idx_end, skip_ts)
% PLOT_MPC_PRED_VS_REAL_MULTI_6STATE_DET
% --------------------------------------------------------------
% Usa:
%   out.out_Nom_external_state          : stato nominale (6 componenti)
%   out.out_Plant_state                 : stato plant (6 componenti)
%   out.out_Nom_GP_external_state_mean  : predizione MPC (mean) [Np x 6 x Ns]
%   out.out_Nom_GP_external_state_variance : predizione MPC (var) [Np x 6 x Ns]
%
% Plot:
%   - plant e nominale CONTINUI tra due aggiornamenti MPC;
%   - ogni "skip_ts" passi di simulazione sovrappone l'orizzonte MPC
%     (nom+GP) + banda ±2σ per TUTTE e 6 le componenti dello stato:
%       [X, Y, phi, vx, vy, omega].
%
% INPUT:
%   out        : Simulink.SimulationOutput
%   Nm         : periodo di aggiornamento MPC in passi di simulazione
%                (es: se Ts=0.01 e Ts_MPC=0.05 => Nm=5)
%   idx_start  : indice del PRIMO aggiornamento MPC da considerare
%   idx_end    : indice dell'ULTIMO aggiornamento MPC da considerare
%                (se 0 -> usa tutti gli update fino alla fine)
%   skip_ts    : distanza minima (in passi di simulazione) tra due
%                orizzonti da plottare (default = 100).
% --------------------------------------------------------------
fprintf('Function Inputs: out, Nm, idx_start, idx_end=default=all_int,skip_ts=default=100=1s')
if nargin < 5 || isempty(skip_ts)
    skip_ts = 100;   % es: ~1 s se Ts=0.01
end

%% 1) Estrai tempo e predizioni (mean + var)
t      = out.out_Nom_GP_external_state_mean.time;         % [Ns x 1]
Mu_raw = out.out_Nom_GP_external_state_mean.signals.values;
Sv_raw = out.out_Nom_GP_external_state_variance.signals.values;

sz = size(Mu_raw);
if numel(sz) ~= 3
    error('Mi aspetto un tensore 3D per Mu_all (horizon x states x time).');
end

% Vogliamo Mu_all con shape [Np x 6 x Ns]:
if sz(2) == 6
    % Caso 1: [Np x 6 x Ns]
    Np    = sz(1);
    ncomp = sz(2);
    Ns    = sz(3);
    Mu_all = Mu_raw;
    Sv_all = Sv_raw;
elseif sz(1) == 6
    % Caso 2: [6 x Np x Ns] (stati nella prima dim)
    Np    = sz(2);
    ncomp = sz(1);
    Ns    = sz(3);
    Mu_all = permute(Mu_raw, [2 1 3]); % [Np x 6 x Ns]
    Sv_all = permute(Sv_raw, [2 1 3]); % [Np x 6 x Ns]
else
    error('Dimensioni Mu_all non riconosciute: %s', mat2str(sz));
end

if ncomp ~= 6
    error('Mi aspetto 6 componenti in Mu_all (X,Y,phi,vx,vy,omega).');
end

%% 2) Estrai stato nominale e plant (tutte e 6 le componenti)
Xnom = out.out_Nom_external_state.signals.values;
Xpl  = out.out_Plant_state.signals.values;

while ndims(Xnom) > 2, Xnom = squeeze(Xnom); end
while ndims(Xpl)  > 2, Xpl  = squeeze(Xpl);  end

% Portiamo entrambi a [Ns x 6]
if size(Xnom,1) == Ns
    Xnom_mat = Xnom(:,1:6);
elseif size(Xnom,2) == Ns
    Xnom_mat = Xnom(1:6,:).';
else
    error('Dimensioni di out.out_Nom_external_state non riconosciute.');
end

if size(Xpl,1) == Ns
    Xpl_mat = Xpl(:,1:6);
elseif size(Xpl,2) == Ns
    Xpl_mat = Xpl(1:6,:).';
else
    error('Dimensioni di out.out_Plant_state non riconosciute.');
end

%% 3) Definisci gli istanti di aggiornamento MPC in modo DETERMINISTICO
idx_mpc  = 1:Nm:Ns;      % 1, 1+Nm, 1+2Nm, ...
nUpdates = numel(idx_mpc);

if nUpdates == 0
    error('Nessun update MPC trovato con Nm=%d (Ns=%d).', Nm, Ns);
end

% Gestione idx_start / idx_end sugli UPDATE
if nargin < 3 || isempty(idx_start)
    idx_start = 1;
end
idx_start = max(1, idx_start);
if idx_start > nUpdates
    error('idx_start > nUpdates (%d)', nUpdates);
end

if nargin < 4 || isempty(idx_end) || idx_end == 0
    idx_end = nUpdates;
end
idx_end = min(idx_end, nUpdates);

if idx_end < idx_start
    warning('idx_end < idx_start, li scambio.');
    tmp       = idx_start;
    idx_start = idx_end;
    idx_end   = tmp;
end

%% 4) Range temporale globale da plottare
k_start = idx_mpc(idx_start);               
k_end   = min(idx_mpc(idx_end) + Np*Nm, Ns);
k_range = k_start:k_end;
t_range = t(k_range);

Xnom_r = Xnom_mat(k_range,:);   % [Nr x 6]
Xpl_r  = Xpl_mat(k_range,:);    % [Nr x 6]

%% 5) Costruisci lista di aggiornamenti MPC da plottare (sparsificata)
idx_sel = idx_start;
last_k0 = idx_mpc(idx_start);

for u = (idx_start+1):idx_end
    k0_cand = idx_mpc(u);
    if (k0_cand - last_k0) >= skip_ts
        idx_sel(end+1) = u; %#ok<AGROW>
        last_k0 = k0_cand;
    end
end

%% 6) Helper per area colorata
    function hPatch = plot_shaded_band(tvec, mu, sigma, col)
        x_patch = [tvec; flipud(tvec)];
        y_patch = [mu + 2*sigma; flipud(mu - 2*sigma)];
        hPatch = fill(x_patch, y_patch, col, ...
            'FaceAlpha', 0.12, 'EdgeColor', 'none');
    end

%% 7) Figure per TUTTE e 6 le componenti

stateNames   = {'X','Y','\phi','v_x','v_y','\omega'};
stateYLabels = {'X [m]','Y [m]','\phi [rad]', ...
                'v_x [m/s]','v_y [m/s]','\omega [rad/s]'};

nStates = 6;
figs    = gobjects(nStates,1);
h_pl    = gobjects(nStates,1);
h_nom   = gobjects(nStates,1);

for i = 1:nStates
    figs(i) = figure;
    hold on; grid on;
    h_pl(i)  = plot(t_range, Xpl_r(:,i),  'k','LineWidth',1.2);
    h_nom(i) = plot(t_range, Xnom_r(:,i), 'g--','LineWidth',1.2);
    title(sprintf('%s - plant vs nominale + orizzonti MPC', stateNames{i}));
    ylabel(stateYLabels{i});
    xlabel('time [s]');
end

%% 8) Sovrapponi orizzonti MPC (nom+GP + banda varianza) per tutte le 6 componenti
%    → qui NON usiamo piu' gli indici k_hor, ma il tempo reale:
%      t_hor = t(k0) + (1:H)*Ts_MPC, con Ts_MPC = Nm * Ts_sim.

firstPred = true;
col_pred  = [0.8 0 0];

% passo di simulazione "effettivo" (assumo regolare)
dt      = mean(diff(t));
Ts_mpc  = Nm * dt;
t_end   = t(end);

for m = 1:numel(idx_sel)
    upd_idx = idx_sel(m);          
    k0      = idx_mpc(upd_idx);    
    t0      = t(k0);

    % Orizzonte di media/varianza calcolato a k0
    Mu_k0 = squeeze(Mu_all(:,:,k0));   % [Np x 6]
    Sv_k0 = squeeze(Sv_all(:,:,k0));   % [Np x 6]

    % Numero di punti effettivi che cadono dentro la simulazione
    maxH = Np;
    if t0 + Ts_mpc*maxH > t_end
        maxH = floor((t_end - t0)/Ts_mpc);
    end
    H = maxH;
    if H <= 0, continue; end

    % Tempi dell'orizzonte (ogni Nm passi simulativi)
    t_hor = t0 + (1:H)' * Ts_mpc;   % [H x 1]

    Mu_hor = Mu_k0(1:H,:);          % [H x 6]
    Sv_hor = Sv_k0(1:H,:);          % [H x 6]

    for i = 1:nStates
        mu_i  = Mu_hor(:,i);
        s2_i  = Sv_hor(:,i);
        sig_i = sqrt(max(s2_i,0));

        figure(figs(i));
        if firstPred
            plot_shaded_band(t_hor, mu_i, sig_i, col_pred);
            plot(t_hor, mu_i, 'Color',col_pred, 'LineWidth',1.5);
        else
            plot_shaded_band(t_hor, mu_i, sig_i, col_pred);
            plot(t_hor, mu_i, 'Color',col_pred, 'LineWidth',1.0);
        end
    end

    firstPred = false;
end

%% 9) Legende finali
for i = 1:nStates
    figure(figs(i));
    legend('plant','nominale','pred (nom+GP)','pred \pm 2\sigma', ...
           'Location','best');
end

end
