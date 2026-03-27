function build_dugoff_LUT_constFz()  % create the Look Up Table (tabella di osservazione)
% Costruisce una LUT Fy(alpha) con modello Dugoff per Fz = 4000 N (costante)
% e la salva in un .mat nella stessa cartella di questo file.
    
    m=1300; %[Kg]vehicle mass
    L=2.6;  %[m]vehicle length 
    L_f=1.2;
    L_r=1.6;
    g=9.81;

    Fz_front = m * g * (L_f / L); % [N]
    Fz_rear = m * g * (L_r / L);    


    % === Parametri gomma (come nel controller) ===
    tm = tireModel.builtin("Light passenger car 205/60R15","Dugoff");

    % === Grid per alpha e Fz ===
    alpha_grid = linspace(-0.35, 0.35, 401);   % [rad] ~ ±20°

    Na = numel(alpha_grid);
 
    FFy_LUT = zeros(Na,1);
    FRy_LUT = zeros(Na,1);

    % === Calcolo LUT for front tyre ===
    for ia = 1:Na
        td = tireData();
        td.alpha  = alpha_grid(ia);
        td.kappa  = 0;     % pure lateral
        td.Fz     = Fz_front;
        td.Vx     = 0;     % tuo setup "quasi statico"
        td.IP     = 2.3*10^5;
        td.omega  = 0;
        td.gamma  = 0;
        td.psidot = 0;

        td = compute(tm, td);
        FFy_LUT(ia,1) = td.Fy;
    end

    % === Salvataggio nella stessa cartella di questo file ===
    thisFile = mfilename('fullpath');
    thisDir  = fileparts(thisFile);
    outFile  = fullfile(thisDir,'dugoff_LUT_FFz_const.mat');

    save(outFile,'alpha_grid','Fz_front','FFy_LUT');
    fprintf('Salvato: %s\n', outFile);



        % === Calcolo LUT for rear tyre ===
    for ia = 1:Na
        td = tireData();
        td.alpha  = alpha_grid(ia);
        td.kappa  = 0;     % pure lateral
        td.Fz     = Fz_rear;
        td.Vx     = 0;     % tuo setup "quasi statico"
        td.omega  = 0;
        td.gamma  = 0;
        td.psidot = 0;

        td = compute(tm, td);
        FRy_LUT(ia,1) = td.Fy;
    end

    % === Salvataggio nella stessa cartella di questo file ===
    thisFile = mfilename('fullpath');
    thisDir  = fileparts(thisFile);
    outFile  = fullfile(thisDir,'dugoff_LUT_FRz_const.mat');

    save(outFile,'alpha_grid','Fz_rear','FRy_LUT');
    fprintf('Salvato: %s\n', outFile);

end


