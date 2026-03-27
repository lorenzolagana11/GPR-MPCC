function build_dugoff_LUT_multiFz()
% Costruisce una LUT Fy(alpha, Fz) con modello Dugoff per diversi Fz
% e la salva in un .mat nella stessa cartella di questo file.

    % === Parametri gomma (come nel controller) ===
    tm = tireModel.builtin("Light passenger car 205/60R15","Dugoff");

    % === Grid per alpha e Fz ===
    alpha_grid = linspace(-0.35, 0.35, 401);   % [rad]
    Fz_grid    = [2000 4000 6000 8000 10000 12000 15000];   % [N]

    Na = numel(alpha_grid);
    Nz = numel(Fz_grid);
    Fy_LUT = zeros(Na, Nz);

    % === Calcolo LUT ===
    for iz = 1:Nz
        Fz = Fz_grid(iz);

        for ia = 1:Na
            td = tireData();
            td.alpha  = alpha_grid(ia);
            td.kappa  = 0;     % pure lateral
            td.Fz     = Fz;
            td.Vx     = 0;     % tuo setup quasi statico
            td.omega  = 0;
            td.gamma  = 0;
            td.psidot = 0;
            td.IP     = 2.3*10^5;

            td = compute(tm, td);
            Fy_LUT(ia,iz) = td.Fy;
        end
    end

    % === Salvataggio nella stessa cartella di questo file ===
    thisFile = mfilename('fullpath');
    thisDir  = fileparts(thisFile);
    outFile  = fullfile(thisDir,'dugoff_LUT_multiFz.mat');

    save(outFile,'alpha_grid','Fz_grid','Fy_LUT');
    fprintf('Salvato: %s\n', outFile);




    % ==========================================================
    % ============== VALIDAZIONE APPROSSIMAZIONE ===============
    % ==========================================================

    % Numero di punti casuali per il test
    Ntest = 1000;

    % Campiono alpha* e Fz* uniformemente nel range della LUT
    alpha_min = alpha_grid(1);
    alpha_max = alpha_grid(end);
    Fz_min    = Fz_grid(1);
    Fz_max    = Fz_grid(end);

    alpha_test = alpha_min + (alpha_max - alpha_min)*rand(Ntest,1);
    Fz_test    = Fz_min    + (Fz_max    - Fz_min   )*rand(Ntest,1);

    Fy_true    = zeros(Ntest,1);
    Fy_approx  = zeros(Ntest,1);

    for i = 1:Ntest
        a_i  = alpha_test(i);
        Fz_i = Fz_test(i);

        % --- Modello "vero" Dugoff ---
        td = tireData();
        td.alpha  = a_i;
        td.kappa  = 0;
        td.Fz     = Fz_i;
        td.Vx     = 0;
        td.omega  = 0;
        td.gamma  = 0;
        td.psidot = 0;
        td.IP     = 2.3*10^5;

        td = compute(tm, td);
        Fy_true(i) = td.Fy;

        % --- Modello approssimato via LUT ---
        Fy_approx(i) = interpFy_LUT(a_i, Fz_i, alpha_grid, Fz_grid, Fy_LUT);
    end

    err      = Fy_approx - Fy_true;
    abs_err  = abs(err);
    rel_err  = err ./ max(abs(Fy_true), 1);   % evita divisioni per 0

    % ================== Grafico 1: Fy_true vs Fy_LUT ==================
    figure;
    plot(Fy_true, Fy_approx, '.', 'DisplayName','Sample points');
    hold on;
    lim = max(abs([Fy_true; Fy_approx]));
    plot([-lim, lim], [-lim, lim], 'k--', 'DisplayName','y = x');
    grid on;
    xlabel('F_y^{true} [N]');
    ylabel('F_y^{LUT} [N]');
    title('Confronto Fy: modello Dugoff vs LUT');
    legend('Location','best');
    axis equal;

    % ================== Grafico 2: errore vs Fz =======================
    figure;
    scatter(Fz_test, err, 15, alpha_test, 'filled');
    colorbar;
    xlabel('F_z [N]');
    ylabel('Errore F_y^{LUT} - F_y^{true} [N]');
    title('Errore vs F_z (colore = \alpha)');
    grid on;

    % ================== Grafico 3: errore vs alpha ====================
    figure;
    scatter(alpha_test, err, 15, Fz_test, 'filled');
    colorbar;
    xlabel('\alpha [rad]');
    ylabel('Errore F_y^{LUT} - F_y^{true} [N]');
    title('Errore vs \alpha (colore = F_z)');
    grid on;

    figure;
    histogram(err, 50);  % o abs_err se preferisci
    grid on;
    xlabel('Errore F_y^{LUT} - F_y^{true} [N]');
    ylabel('Conteggio');
    title('Distribuzione dell''errore di approssimazione');

    % (facoltativo) stampa qualche statistica
    fprintf('Max |errore| = %.2f N\n', max(abs_err));
    fprintf('RMSE        = %.2f N\n', sqrt(mean(err.^2)));
end

% ================== Helper locale per la LUT 2D ======================
function Fy = interpFy_LUT(alpha_f, Fz_star, alpha_grid, Fz_grid, Fy_LUT)
% Interpolazione bilineare "manuale": prima in alpha, poi in Fz

    Fz_vec = Fz_grid(:).';       % [1 x Nz]
    a_vec  = alpha_grid(:);      % [Na x 1]

    % Trova indici in Fz
    if Fz_star <= Fz_vec(1)
        iz_lo = 1; iz_hi = 1;
    elseif Fz_star >= Fz_vec(end)
        iz_lo = numel(Fz_vec); iz_hi = numel(Fz_vec);
    else
        iz_hi = find(Fz_vec >= Fz_star, 1, 'first');
        iz_lo = iz_hi - 1;
    end

    % Interpolo in alpha sulle due curve
    Fy_lo = interp1(a_vec, Fy_LUT(:,iz_lo), alpha_f, 'linear','extrap');
    Fy_hi = interp1(a_vec, Fy_LUT(:,iz_hi), alpha_f, 'linear','extrap');

    % Interpolazione in Fz
    Fz_lo = Fz_vec(iz_lo);
    Fz_hi = Fz_vec(iz_hi);

    if Fz_hi == Fz_lo
        Fy = Fy_lo;
    else
        w  = (Fz_star - Fz_lo) / (Fz_hi - Fz_lo);
        Fy = (1-w)*Fy_lo + w*Fy_hi;
    end
end

