classdef GRP_DMPC < matlab.System
    % Versione LTV-QP:
    % - MPC lineare LTV sugli errori rispetto alla reference
    % - QP con quadprog sulle variazioni di input Δu
    % - Nessun CasADi / Ipopt
    % - GP usato solo come disturbo esterno sul primo passo della predizione
    %   (correzione di mux_h(:,2) = x1_nom + Bd * mu_d0)
    % - Mantiene K ancillare LQR e la logica V2V esistente.
    
    %% ==== PUBLIC PROPERTIES ====
    properties
        id      = 0;
        X_o     = 0;
        xdot_o  = 0;
        Y_o     = 0;
        ydot_o  = 0;
        yaw_o   = 0;
        yaw_rate_o = 0;
    end
    
    properties(Access=private)
        % === Timing e orizzonte ===
        Ts_MPC  (1,1) double = 0.1;
        Np      (1,1) double = 20;   % prediction horizon (steps MPC)

        Ts      (1,1) double = 0.05; % sample time del blocco controller
        Ts_V2V  (1,1) double = 0.10; % sample CAM/OMNeT

        nx=7; %cardinality of states
        nu=3; %cardinality of inputs

        % normalization matricies (scale states and inputs to ~ +/- 1
        Tx = diag(1./[1e3,1e2,0.1,30,5,5,1e3]);
        Tu = diag(1./[1,0.1,10]);
        TDu = diag(1./[1,0.1,10]);

        %Inverse normalization matricies (scale states and inputs to ~ +/- 1
        invTx = diag([1e3,1e2,0.1,30,5,5,1e3]);
        invTu = diag([1,0.1,10]);
        invTDu = diag([1,0.1,10]);

       % bounds = [-1.85,1.60,-0.1, 0.01,-0.5,-0.5,   0.4, -1,-3,  0  , -0.25 ,-0.5, -0.6  ;
       %             -1.75, 1.9, 0.1, 1.2 , 0.5, 0.5,  0.6,  1, 3,  3  ,  0.25 , 0.5, 0.3 ]'; 

        bounds = [-2,-6,-10, 0.01,-1.2,-1,  0, -1,-5.3,  0  , -0.25 ,-1.74533/2, -0.6  ;
                   2, 5 ,10,  1.2 , 1.2, 1,  5,  1, 5.3,  4  ,  0.15 , 1.74533/2, 0.3 ]'; 

        qC = 3;%0.01; % contouring cost
        qCNmult= 500; % increse of terminal contouring cost
        qL= 1000; % lag cost
        qVtheta = 0.1; % theta maximization cost
        qOmega = 1e-1; % yaw rate regularization cost
        qOmegaNmult = 1e0; % yaw rate regularization cost

        rD= 0.5e1; % cost on duty cycle (only used as regularization terms)
        rDelta= 5e4; % cost on steering 
        rVtheta= 10;%1; % cost on virtual velocity

        rdD= 1; % cost on change of duty cycle
        rdDelta= 1e1; % cost on change of steering
        rdVtheta= 1e1; % cost on change of virtual velocity

        q_eta = 250; % cost on soft constraints (TODO implement soft constraints)
        costScale = 0.01;
        qPsi = 1;
        qPsiNmult = 1;


        % === Pesi sugli output [s, e_c] per debug stile IMPO-1 ===
        Qy_MPC (2,2) double = diag([1e3, 1e4]);

        % Lunghezza delle rampe di rallentamento/accellerazione su s
        v_slow_tr_len1 (1,1) double = 1000;  % [m] rampa v_des_leader -> v_des_leader_slow
        v_slow_tr_len2 (1,1) double = 200;  % [m] rampa v_des_leader_slow -> v_des_leader_slow1

        debug_mpc (1,1) logical = true;   % se true stampa log dettagliati

        % === Limiti dinamici / vincoli soft ===
        vx_min (1,1) double = 0.5;
        vx_max (1,1) double = 40;
        road_width (1,1) double = 3.6;
        
        % (Questi parametri restano per futura gestione chance / collisione)
        ps_lane (1,1) double = 0.95;
        ps_coll (1,1) double = 0.95;
        px      (1,1) double = 0.95;
        d_safe  (1,1) double = 8;
        useGP = true;
        use_lane_constraint_chance   = true;
        use_collision_constraint = true;
        beta_lane (1,1) double = 1.65; 
        
        % === Velocità desiderata leader (per costruire s_ref) ===
        v_des_leader      (1,1) double = 22.0;   % [m/s]
        s_thr_slow        (1,1) double = 1880;  % [m]
        v_des_leader_slow (1,1) double = 20.0;   % [m/s]
        s_thr_slow1        (1,1) double = 1934; % [m]
        v_des_leader_slow1 (1,1) double = 15.0;  % [m/s]
        
        % Struttura con reference completa (s, XY, phi, kappa, ...)
        ref
        
        % Parametri modello nominale (per f_nom_next_Fx_frontOnly)
        par_nom (1,1) struct = struct();
        
        % === Pesi LQR/ancillare (progetto K) ===
        Qx      (6,6) double = diag([0.1 0.1 0.1 10 10 10]);
        Ru      (2,2) double = diag([1 1]);
        
        % === Gaussian Process (usato solo esternamente all'MPC) ===
        Sigma_w (3,1) double = [0; 0; 0];
        GP
        DS
        
        % === Pesi MPC lineare sugli stati e sugli input ===
        Qx_MPC = diag([1e3, 1e3, 1e7, 1e3, 1e7, 1e7]);
        P_terminal (6,6) double = diag([1e8, 1e8, 1e8, 1e8, 1e8, 1e8]);
        Ru_MPC (2,2) double = diag([1 3000]);

        % Peso tracking velocità longitudinale vx (errore vx - vx_ref)
        q_vx_MPC (1,1) double = 1e8;   % <-- da tarare (prova 1e3..1e6)

        % === Parametri veicolo ===
        g   double = 9.81;
        m   double = 1300;
        L   double = 2.8;
        L_f double = 1.4;
        L_r double = 1.4;
        mu  double = 0.9;
        
        % === Limiti input ===
        Fx_min double = -6000;
        Fx_max double =  3000;
        Fx_rate_up   double =  4000;
        Fx_rate_down double = 15000;
    
        delta_max      double = deg2rad(3);
        delta_rate_max double = deg2rad(14);
    
        vx_stop_thresh double = 0.5;
        
        % === Tyre LUT (per forze laterali per Simulink) ===
        Fz_tot   double
        Fz_front double
        Fz_rear  double
        
        LUT_file_constFFz char = 'dugoff_LUT_FFz_const.mat';
        LUT_file_constFRz char = 'dugoff_LUT_FRz_const.mat';
        LUT_file_multiFz  char = 'dugoff_LUT_multiFz.mat';
        
        % === Debug / V2V ===
        thr_oper_ms = 400;
        thr_degr_ms = 800;
        debug_comm  = false;
        debug_QoS   = false;
        debug_Tx    = false;
        
        d0   (1,1) double = 20;  % distanza desiderata fra veicoli nella reference cooperativa
        nRow double = [];

        % === Speed scaling rispetto a s ===
        use_speed_scaling (1,1) logical = false;  % attivabile da mask o da codice
        s_vscale_start   (1,1) double  = 300;     % [m] inizio rallentamento
        s_vscale_end     (1,1) double  = 350;     % [m] fine rallentamento
        v_scale_min      (1,1) double  = 0.4;     % fattore minimo sulla vx_ref

        % indici degli stati nel vettore x (adatta ai tuoi)
        idx_x    = int32(1);   % x (curvilineare)
        idx_y    = int32(2);   % y
        idx_p    = int32(3);   % Yaw
        idx_vx   = int32(4);   % v_x
        idx_vy   = int32(5);   % v_y
        idx_om   = int32(6);  % Yaw rate = omega
        idx_s    = int32(7);   %theta/s
    %end
    
    %% ==== PRIVATE PROPERTIES ====

                Nm      (1,1) double         % = Ts_MPC / Ts
        Gy_MPC (2,2) double = diag([0, 0]);   % se vuoi anche J_ass, altrimenti resta 0
        
        % === Stato MPC / warm-start ===
        isFirstMPC logical = true;
        dtMPC       double
        
        % Traiettoria media e (per compatibilità) "covarianza"
        mux_h       double = [];   % 6 x (Np+1)
        Sx_h        double = [];   % (Np+1) x 6   (qui sempre zero)
        
        % Ultimo controllo nominale (per i passi intermedi)
        u_nom_last (2,1) double = [0;0];
        last_opt_u_trj double = [];   % Np x 2
        last_full_state double = []; 
        last_opt_s_trj double = [];   % Np x 1
        assumed_trj   double = [];    % Np x 1 (reference assumpta per follower)
        
        % Ancillary feedback K
        K           (2,6) double = zeros(2,6);
        K_last_valid (2,6) double = zeros(2,6);
        
        % Forze salvate per Simulink
        FF_last (2,1) double = [0;0];
        FR_last (2,1) double = [0;0];
        Fx_last    (1,1) double = 0;
        delta_last (1,1) double = 0;
        
        Next_Veh_Mean_State
        FFy_TyreFrame_first
        FRy_BodyFrame_first
        
        % LUT gomme
        alpha_grid_constFFz   double
        Fz_grid_constFFz      double
        FFy_LUT_constFFz      double
    
        alpha_grid_constFRz   double
        Fz_grid_constFRz      double
        FRy_LUT_constFRz      double
    
        alpha_grid_multiFz   double
        Fz_grid_multiFz      double
        Fy_LUT_multiFz       double
        
        % V2X buses
        Bus_VehState
        RxTemplate
        TxTemplate
        CamTemplate
        DenmTemplate
        last_Rx
        QoS = struct('lead',"operational", 'pred',"operational", 'predpred',"operational");
        first_access logical = true;
        
        % Step interno (per Ts vs Ts_MPC)
        stepCount   (1,1) double = 0;
        
        % Debug MPC
        dbg_s_ref_trj   double = [];
        dbg_s_ass_trj   double = [];
        dbg_s_trj       double = [];
        dbg_e_c_trj     double = [];
        dbg_u_trj       double = [];
        
        debug_Rx = false;
        
        % Tyre forces debug
        FFy_TyreFrame_first_val double = 0;
        FRy_BodyFrame_first_val double = 0;
        
        % === Disturbo GP (esterno all'MPC) ===
        Bd          double = [];          % matrice che mappa d -> stato (per [ax,ay,omegaDot])
        mu_d_last   (3,1) double = [0;0;0];
        s2_d_last   (3,1) double = [0;0;0];
    end
    
    %% ==== SETUP / INTERFACCIA SIMULINK ====
    methods(Access=protected)
        
        function setupImpl(obj)
            % Legge P dal workspace se esiste (per Ts, Np, ecc.)
            if evalin('base','exist(''P'',''var'')')
                P = evalin('base','P');
                if isfield(P,'Ts_ctrl'),   obj.Ts_MPC  = P.Ts_MPC; end
                if isfield(P,'Ts'),        obj.Ts      = P.Ts;      end
                if isfield(P,'Ts_cam'),    obj.Ts_V2V  = P.Ts_cam;  end
                if isfield(P,'pred_horiz'),obj.Np      = P.pred_horiz;  end
            end
            
            obj.Nm    = obj.Ts_MPC / obj.Ts;
            obj.dtMPC = obj.Ts_MPC;
            
            obj.Next_Veh_Mean_State     = Simulink.Bus.createMATLABStruct('Bus_VehState');
            obj.FFy_TyreFrame_first_val = 0;
            obj.FRy_BodyFrame_first_val = 0;
            obj.FF_last    = [0;0];
            obj.FR_last    = [0;0];
            obj.Fx_last    = 0;
            obj.delta_last = 0;
            
            if evalin('base','exist(''GP'',''var'')')
                obj.GP = evalin('base','GP');
            end
            if evalin('base','exist(''DS'',''var'')')
                obj.DS = evalin('base','DS');
            end
            
            assert(evalin('base','exist(''Bus_V2X_TX'',''var'')==1'), ...
                'Bus_V2X_TX non trovato nel base workspace.');
            assert(evalin('base','exist(''Bus_CAM'',''var'')==1'), ...
                'Bus_CAM non trovato nel base workspace.');
            assert(evalin('base','exist(''Bus_DENM'',''var'')==1'), ...
                'Bus_DENM non trovato nel base workspace.');
            
            obj.last_Rx      = Simulink.Bus.createMATLABStruct('Bus_OMNeT_Veh');
            obj.RxTemplate   = Simulink.Bus.createMATLABStruct('Bus_OMNeT_Veh');
            obj.TxTemplate   = Simulink.Bus.createMATLABStruct('Bus_V2X_TX');
            obj.CamTemplate  = Simulink.Bus.createMATLABStruct('Bus_CAM');
            obj.DenmTemplate = Simulink.Bus.createMATLABStruct('Bus_DENM');
            obj.Bus_VehState = Simulink.Bus.createMATLABStruct('Bus_VehState');
            obj.first_access = true;
            
            obj.stepCount = 0;
            
            % === Carica LUT gomme ===
            classFile = mfilename('fullpath');
            classDir  = fileparts(classFile);
            projRoot  = fileparts(classDir);
            projRoot  = fullfile(projRoot, '+tyres');
            
            LUTpath_constFFz = fullfile(projRoot, obj.LUT_file_constFFz);
            S_FFz = load(LUTpath_constFFz, 'alpha_grid', 'Fz_front', 'FFy_LUT');
            obj.alpha_grid_constFFz = S_FFz.alpha_grid;
            obj.Fz_grid_constFFz    = S_FFz.Fz_front;
            obj.FFy_LUT_constFFz    = S_FFz.FFy_LUT;
    
            LUTpath_constFRz = fullfile(projRoot, obj.LUT_file_constFRz);
            S_FRz = load(LUTpath_constFRz, 'alpha_grid', 'Fz_rear', 'FRy_LUT');
            obj.alpha_grid_constFRz = S_FRz.alpha_grid;
            obj.Fz_grid_constFRz    = S_FRz.Fz_rear;
            obj.FRy_LUT_constFRz    = S_FRz.FRy_LUT;
    
            LUTpath_multiFz = fullfile(projRoot, obj.LUT_file_multiFz);
            S_Rz = load(LUTpath_multiFz, 'alpha_grid', 'Fz_grid', 'Fy_LUT');
            obj.alpha_grid_multiFz = S_Rz.alpha_grid;
            obj.Fz_grid_multiFz    = S_Rz.Fz_grid;
            obj.Fy_LUT_multiFz     = S_Rz.Fy_LUT;
    
            obj.Fz_front = obj.m * obj.g * (obj.L_f / obj.L);
            obj.Fz_rear  = obj.m * obj.g * (obj.L_r / obj.L);
            
            obj.K = zeros(2,6);
            
            obj.assumed_trj    = zeros(obj.Np,1);
            obj.last_opt_s_trj = zeros(obj.Np,1);
            obj.last_opt_u_trj = zeros(3,obj.Np);
            obj.last_full_state = zeros(obj.Np,7);
            
            % Matrice di adiacenza per riferimento cooperativo
            if evalin('base','exist(''Nw'',''var'')')
                Nw = evalin('base','Nw');
                obj.nRow = Nw(obj.id,:);
            end
            
            if evalin('base','exist(''ref'',''var'')')
                obj.ref = evalin('base','ref');
            else
                error('GRP_DMPC: "ref" non trovato nel base workspace.');
            end
            
            % === Disturbo GP: mappa d -> [vx,vy,omega] ===
            % d = [ax_res; ay_res; omegaDot_res]  -> x_{k+1} += Bd * d
            obj.Bd = [zeros(3,3); eye(3)];  % 6x3
            
            % Inizializza mux_h e Sx_h
            obj.mux_h = zeros(6, obj.Np+1);
            obj.Sx_h  = zeros(obj.Np+1, 6);

        end
        
        
        function [Tx,Fx_cmd,FFxy_bdfrm,FRxy_bdfrm,delta_cmd,Next_Veh_Mean_State,S_x_h,Mu_x_h] =  ...
                stepImpl(obj, plantState, Rx)

                Fx_cmd     = obj.Fx_last;
                delta_cmd  = obj.delta_last;
                FFxy_bdfrm = obj.FF_last;
                FRxy_bdfrm = obj.FR_last;
                S_x_h      = zeros(obj.Np,6);
                Mu_x_h     = zeros(obj.Np,6);
                
            if obj.stepCount == 0
                % === New MPCC iteration (every obj.Ts_MPC) ===
                
                if obj.debug_comm
                    fprintf('controller vehicle-%d @ t=%.3f\n', obj.id, getCurrentTime(obj));
                    disp(Rx);
                end
                
                %% RX - Network Layer 
                % Update QoS 
                if obj.id~=1
                    if obj.first_access
                        obj.last_Rx = Rx;
                    else
                        obj.QoS_evaluator(Rx, 'lead');
                        obj.QoS_evaluator(Rx, 'pred');
                        obj.QoS_evaluator(Rx, 'predpred');
                    end
                end

                cam_valid_pred = false;
                Sigma_neigh_xy = zeros(2,obj.Np);
                % needed for collision avoidance
                if Rx.cam_valid_pred
                    cam_valid_pred = true;
                    Sigma_neigh_xy = Rx.cam_pred.sig_path;  % 2xNp già nel CAM
                end

                %% --- Store previous trj for GP ---
                if obj.isFirstMPC || isempty(obj.mux_h) || size(obj.mux_h,2) ~= obj.Np+1
                    x_prev_seq = [];
                else
                    x_prev_seq = obj.mux_h;      % 6 x (Np+1)
                end
                if isempty(obj.last_opt_u_trj) || size(obj.last_opt_u_trj,1) ~= obj.Np
                    u_prev_seq = [];
                else
                    u_prev_seq = obj.last_opt_u_trj;  % Np x 2
                end

                %% Initial state and initialization of MPC sequences
                x0 = plantState(:);

                obj.mux_h = zeros(6, obj.Np+1);  obj.mux_h(:,1) = x0;
                obj.Sx_h = zeros(6, obj.Np+1);
                
                % === Calcola s_now e reference su s ===
                [s_now, ec_now] = obj.localOutputFromState(x0); %world.project_point_on_reference
                
                %% genetrate the references on s
                if obj.isFirstMPC
                    v_nom = obj.v_des_leader;
                    s_ref_trj = s_now + (1:obj.Np).' * v_nom * obj.Ts_MPC;
                    s_max = obj.ref.s(end);
                    s_ref_trj(s_ref_trj > s_max) = s_max;
                    obj.assumed_trj    = s_ref_trj;
                    obj.last_opt_s_trj = s_ref_trj;
                else
                    obj.updateAssumedTrajectory();
                    if obj.id == 1
                        s_ref_trj = obj.localBuildLeaderRef(s_now);
                    else
                        s_ref_trj = obj.localBuildNeighbourAverageRef(Rx);
                        s_ref_trj = obj.localBuildLeaderRef(s_now); % per debug
                        if isempty(s_ref_trj)
                            s_ref_trj = obj.assumed_trj;
                        end
                    end
                end
                
                % Sequenza s_ref (N+1): comincia da s_now
                s_ref_seq = [s_now; s_ref_trj(:)];   % (Np+1)x1

                
                %% === Progetta K ancillare al punto di lavoro attuale ===
                u_op   = [obj.Fx_last; obj.delta_last];
                obj.K  = obj.localDesignAncillaryK(x0, u_op);
       
                %% generate cooperativeness
                obj.localUpdateGi_IMPO();

                %% === Risolvi MPC lineare LTV sugli errori (senza GP) ===
                [Fx_r_cmd, delta_cmd, mux_h_new, Sx_h_new, s_trj_opt, u_trj_opt] =...
                obj.solveMPC_LTV_QP(x0, s_ref_seq,x_prev_seq,u_prev_seq,cam_valid_pred, Sigma_neigh_xy, obj.isFirstMPC);
                
                fprintf('veicolo %d al tempo %f4: \n' ,obj.id,obj.getCurrentTime())
                %% applica controllo e preparazione degli input
                obj.mux_h          = mux_h_new;
                obj.Sx_h           = Sx_h_new;
                obj.last_opt_s_trj = s_trj_opt;
                obj.last_opt_u_trj = u_trj_opt;
                %obj.assumed_trj    = obj.assumed_trj; % aggiornata prima
                                
                % === Controllo nominale + ancillare ===
                u_nom = [Fx_r_cmd; delta_cmd];
                obj.u_nom_last = u_nom;
                
                mu_x0   = obj.mux_h(:,1);
                x_real  = x0(:);
                e_x     = mu_x0 - x_real;
                %u_corr  = obj.K * e_x;
                %u_plant = u_nom + u_corr;
                u_plant = u_nom;
                
                Fx_cmd    = min(max(u_plant(1), obj.Fx_min),  obj.Fx_max);
                delta_cmd = min(max(u_plant(2), -obj.delta_max), obj.delta_max);
                
                % Stato medio al prossimo istante MPC (già GP-corrected in mux_h(:,2))
                x1 = obj.mux_h(:,2);
                Next_Veh = obj.Bus_VehState;
                Next_Veh.X        = x1(1);
                Next_Veh.Y        = x1(2);
                Next_Veh.yaw      = x1(3);
                Next_Veh.vx       = x1(4);
                Next_Veh.vy       = x1(5);
                Next_Veh.yaw_rate = x1(6);
                obj.Next_Veh_Mean_State = Next_Veh;
                Next_Veh_Mean_State      = Next_Veh;
                
                obj.Fx_last    = Fx_cmd;
                obj.delta_last = delta_cmd;
                

                %% Tx - Network Interface
                Tx        = obj.TxTemplate;
                Tx.cam    = obj.CamTemplate;
                Tx.denm   = obj.DenmTemplate;
                
                Tx.cam.id        = obj.id;
                Tx.cam.t_tx      = getCurrentTime(obj);
                Tx.cam.X         = obj.mux_h(1,1);
                Tx.cam.Y         = obj.mux_h(2,1);
                Tx.cam.yaw       = obj.mux_h(3,1);
                Tx.cam.vx        = obj.mux_h(4,1);
                Tx.cam.vy        = obj.mux_h(5,1);
                Tx.cam.yaw_rate  = obj.mux_h(6,1);
                Tx.cam.mu_path   = obj.mux_h(1:2,2:end);
                Tx.cam.sig_path  = obj.Sx_h(2:end,1:2).';
                Tx.cam_valid     = true;
                
                Mu_x_h = obj.mux_h(:,2:end).';
                S_x_h  = obj.Sx_h(2:end,:);
                
                obj.isFirstMPC = false;

            else
                % === Passo intermedio (fra due MPC) ===
                Tx = obj.TxTemplate;
                Tx.cam_valid = false;
                
                u_nom = obj.u_nom_last;
                mu_x0 = obj.mux_h(:,1);
                x_real = plantState(:);
                e_x    = mu_x0 - x_real;
                u_corr = obj.K * e_x;
                u_plant = u_nom ;
                
                Fx_cmd    = min(max(u_plant(1), obj.Fx_min),  obj.Fx_max);
                delta_cmd = min(max(u_plant(2), -obj.delta_max), obj.delta_max);
                

                obj.Fx_last    = Fx_cmd;
                obj.delta_last = delta_cmd;

                
                Next_Veh_Mean_State = obj.Next_Veh_Mean_State;
                
                Mu_x_h = obj.mux_h(:,2:end).';
                S_x_h  = obj.Sx_h(2:end,:);
            end
            
            % === Aggiorna contatori interni ===
            obj.stepCount = obj.stepCount + 1;
            if obj.stepCount >= obj.Nm
                obj.stepCount = 0;
            end
            
            if Rx.denm_valid 
                % non usato ora
            end
            if Rx.cam_valid_lead 
                obj.last_Rx.cam_valid_lead = true;
                obj.last_Rx.cam_lead       = Rx.cam_lead;
            end
            if Rx.cam_valid_pred 
                obj.last_Rx.cam_valid_pred = true;
                obj.last_Rx.cam_pred       = Rx.cam_pred;
            end
            if Rx.cam_valid_predpred 
                obj.last_Rx.cam_valid_predpred = true;
                obj.last_Rx.cam_predpred       = Rx.cam_predpred;
            end
            obj.first_access = false;
        end
        
        function resetImpl(obj)
            obj.isFirstMPC = true;
            obj.u_nom_last = [0;0];
            obj.first_access = true;
            
            obj.QoS = struct('lead',"operational", 'pred',"operational", 'predpred',"operational");
            obj.last_Rx = Simulink.Bus.createMATLABStruct('Bus_OMNeT_Veh');
            
            obj.stepCount = 0;
            obj.mux_h     = zeros(6, obj.Np+1);
            obj.Sx_h      = zeros(obj.Np+1,6);
            
            obj.FF_last    = [0;0];
            obj.FR_last    = [0;0];
            obj.Fx_last    = 0;
            obj.delta_last = 0;
            
            obj.K           = zeros(2,6);
            obj.K_last_valid= zeros(2,6);
            
            obj.Next_Veh_Mean_State = obj.Bus_VehState;
            
            obj.assumed_trj    = zeros(obj.Np,1);
            obj.last_opt_s_trj = zeros(obj.Np,1);
            obj.last_opt_u_trj = zeros(obj.Np,3);
            obj.last_full_state = zeros(obj.Np,7);
            
            obj.mu_d_last = [0;0;0];
            obj.s2_d_last = [0;0;0];
        end
        
        % ==== Simulink type info ====
        function n = getNumOutputsImpl(~), n = 8; end
        
        function [sz1,sz2,sz3,sz4,sz5,sz6,sz7,sz8] = getOutputSizeImpl(obj)
            sz1 = [1 1];           % Tx (Bus)
            sz2 = [1 1];           % Fx_cmd
            sz3 = [2 1];           % FFxy
            sz4 = [2 1];           % FRxy
            sz5 = [1 1];           % delta_cmd
            sz6 = [1 1];           % NextVehState (Bus)
            sz7 = [obj.Np 6];      % S_x_h
            sz8 = [obj.Np 6];      % Mu_x_h
        end
        
        function [dt1,dt2,dt3,dt4,dt5,dt6,dt7,dt8] = getOutputDataTypeImpl(~)
            dt1='Bus: Bus_V2X_TX'; dt2='double'; dt3='double';
            dt4='double'; dt5='double'; dt6='Bus: Bus_VehState';
            dt7='double'; dt8='double';
        end
        
        function [c1,c2,c3,c4,c5,c6,c7,c8] = isOutputComplexImpl(~)
            c1=false; c2=false; c3=false; c4=false;
            c5=false; c6=false; c7=false; c8=false;
        end
        
        function [f1,f2,f3,f4,f5,f6,f7,f8] = isOutputFixedSizeImpl(~)
            f1=true; f2=true; f3=true; f4=true;
            f5=true; f6=true; f7=true; f8=true;
        end
        
        function n = getNumInputsImpl(~), n = 2; end
        
        function [szplantState,szRx] = getInputSizeImpl(~)
            szplantState = [6 1];
            szRx         = [1 1];
        end
        
        function [plantState,dtRx] = getInputDataTypeImpl(~)
            plantState = 'double';
            dtRx       = 'Bus: Bus_OMNeT_Veh';
        end
        
        function [cplantState,cRx] = isInputComplexImpl(~)
            cplantState= false;
            cRx        = false;
        end
        
        function [fplantState,fRx] = isInputFixedSizeImpl(~)
            fplantState=true;
            fRx        = true;
        end
        
        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, ...
                'Type',       'Discrete', ...
                'SampleTime', obj.Ts);
        end
    end
    
    %% ==== METODI PRIVATI: MPC LINEARE, REF, LQR, GP, ECC. ====
    methods(Access=private)
        function [phi_ref, kappa] = refHeadingFromS(obj, s)
            % ritorna heading della centerline e curvatura kappa = dphi/ds
            L = obj.ref.s(end);
            s = min(max(s, 0), L);

            % prova a prendere anche kappa direttamente
            try
                [~, phi_ref, ~, ~, kappa] = world.pose_from_s(obj.ref, s);
            catch
                % fallback: solo phi
                [~, phi_ref] = world.pose_from_s(obj.ref, s);
                kappa = NaN;
            end

            % fallback numerico se kappa non disponibile
            if isempty(kappa) || ~isfinite(kappa)
                ds = 0.5;  % [m] passo FD (ok per pista/strada)
                sp = min(s + ds, L);
                sm = max(s - ds, 0);

                [~, phi_p] = world.pose_from_s(obj.ref, sp);
                [~, phi_m] = world.pose_from_s(obj.ref, sm);

                kappa = obj.wrapToPi_local(phi_p - phi_m) / max(sp - sm, 1e-6);
            end
        end

        % Costruzione e soluzione QP MPC lineare
        function [Fx_r_cmd, delta_cmd, mux_h, Sx_h, s_trj_opt, u_trj_opt] =...
                solveMPC_LTV_QP(obj,X0, s_ref_seq,x_prev_seq,u_prev_seq,cam_valid_pred, Sigma_neigh_xy,isFirstMPC)
           
            Np  = obj.Np;  nx = obj.nx;  nu = obj.nu;

            idx_x = 1;  idx_y = 2;   idx_p = 3;  idx_vx = 4;
            idx_vy = 5;  idx_om = 6;    idx_s = 7;
            
            s_now = s_ref_seq(1);   s_ref_trj = s_ref_seq(2:end);
            x0 = [X0 ;s_now];
            x_hor = repmat(x0,1,Np+1);

            %if obj.id==1
            v_now = obj.desiredSpeedFromS(s_now);
            %end
          

            % prime iterazioni a vuoto per trovare la traiettoria dello
            % stato ottima su cui poi linearizare il tutto 
            if isFirstMPC

             % x0 is chosen:
                % X0 form run_first;
                % Y0 form run_first;   pose of the vehicle
                % Yaw0 from run_first; 
                % xdot0 from make_top_model   -> t.c. = x0_des
                % ydot0 from make_top_model;  -> typical choice = 0
                % yawrate0 from make_top_model;  -> typical choice = 0
              % s_now must be added to the state

                % x0 = vehicle in the starting pose with only 
                % longituindal velocity, to satisfy the reference

                vx0 = 22;
                
                for i = 2:Np+1
                    s_next = s_now + (i-1)*obj.Ts_MPC * vx0;
                    [XY_proj_s_next, yaw_next, t_hat, n_hat] = world.pose_from_s(obj.ref,s_next);
                    % phi_next can jump by two pi, make sure there are no jumps in the
  
                    % initial guess
                    if (x_hor(idx_p,i-1)-yaw_next) < -pi
                        yaw_next = yaw_next-2*pi;
                    end
                    if (x_hor(idx_p,i-1)-yaw_next) > pi
                        yaw_next = yaw_next+2*pi;
                    end
                    x_hor(:,i) = [XY_proj_s_next(1),XY_proj_s_next(2),... % point on centerline
                        yaw_next,... % aligned with centerline
                        x0(idx_vx),x0(idx_vy),x0(idx_om),s_next]'; %driving straight with vx0, and correct theta progress
                end


                u_hor = zeros(3,Np); % zero inputs
                for i=1:Np
                    u_hor(3,i)=22;
                end
                u_prev = zeros(3,1); % last input is zero
                u_prev(3)=22;

                for i = 1:5
                    % formulate MPCC problem and solve it
                    Iter_damping = 0.05; % 0 no damping
                    [x_up, u_up, b, exitflag] = obj.build_solve_QP( x_hor, u_hor, x0, u_prev,s_ref_seq);
                    
                    x_hor = Iter_damping*x_hor + (1-Iter_damping)*x_up;
                    u_hor = Iter_damping*u_hor + (1-Iter_damping)*u_up;
                    % disp(round((x_hor),4)); disp(round((u_hor),4));
                end
                disp('stato ottimo')
                disp(round((x_hor),4));
                disp('input ottimo finale nell" orizzonte:')
                disp(round((u_hor),4));
                disp('input ottimo finale da applicare al plant')
                disp(round((u_hor(:,1)),4));
                
                u_trj_opt = u_hor;
                s_trj_opt = x_hor(idx_s,:);

                Cm1 = 17303/2;
                Cm2 = 175;
                Cr0 = 120;
                Cr2 =0.5*1.225*0.35*2.5;
                % dove X0 è plantstate
                v_x = X0(idx_vx);
                D = u_trj_opt(1,1);
                Fx_r_cmd  = (Cm1*D-Cm2*u_hor(1,1)*v_x-Cr0-Cr2*v_x^2)
                delta_cmd = u_trj_opt(2,1);

                % TODO add GP
                mux_h      = x_hor(1:6,:);

                %[mu_d0, s2_d0] = obj.predict(z_phys0);  
                %obj.mu_d_last  = mu_d0;
                %obj.s2_d_last  = s2_d0;

                Sigma_x0=[0;0;0];
                Sigma0      = diag(Sigma_x0); % sigma iniziale sullo stato del veicolo
                Sigma_w_proc= diag(obj.Sigma_w);
                Sigma_gp1   = zeros(3,3);

%                Sigma_seq = cell(Np+1,1);
%                Sigma_seq{1} = Sigma0;

                % for k = 1:Np
                %    Sigma_d_k = Sigma_w_proc;
                %     %A_k = A_seq{k};
                %     %Sigma_seq{k+1} = A_k * Sigma_seq{k} * A_k' + obj.Bd * Sigma_d_k * obj.Bd.';
                %     Sigma_seq{k+1} = Sigma_d_k;
                % end

                Sx_h = zeros(Np+1, nx-1);
%                for k = 1:Np+1
%                    Sx_h(k,:) = diag(Sigma_seq{k}).';
%                end

                % Salva per uso interno/output
                obj.mux_h          = mux_h;
                obj.Sx_h           = Sx_h;
                obj.last_opt_s_trj = s_trj_opt;
                obj.last_opt_u_trj = u_trj_opt;
                obj.last_full_state = x_hor;

            else
                disp('___________________________________________________')
                [Xhor, Uhor] = obj.warmstart_shift(obj.last_full_state, obj.last_opt_u_trj, x0, obj.Ts_MPC, obj.ref.s(end), 3, 7); 
                u_hor =  Uhor;
                u_prev = [obj.last_opt_u_trj(1,1);
                    obj.delta_last;
                    obj.last_opt_u_trj(3,1)];   % oppure obj.desiredSpeedFromS(s_now)
                x_hor = Xhor;
                 


                % s_now = s_ref_seq(1);   s_ref_trj = s_ref_seq(2:end);
                % x0 = [X0 ;s_now];
                % x_hor = repmat(x0,1,Np+1);
                %
                % v_now = obj.desiredSpeedFromS(s_now);

                FFxy_bdfrm_new = zeros(2,1);
                FRxy_bdfrm_new = zeros(2,1);

                % doing multiple damped "SQP" steps
                for i = 1:1
                    % formulate MPCC problem and solve it
                    Iter_damping = 0.0; % 0 no damping
                    [x_up, u_up, b, exitflag] = obj.build_solve_QP( x_hor, u_hor, x0, u_prev,s_ref_seq);

                    x_hor = Iter_damping*x_hor + (1-Iter_damping)*x_up;
                    u_hor = Iter_damping*u_hor + (1-Iter_damping)*u_up;
                end

                disp('sttao ottimo')
                disp(round((x_hor),4));
                disp('input ottimo finale nell" orizzonte:')
                disp(round((u_hor),4));
                disp('input ottimo finale da applicare al plant')
                disp(round((u_hor(:,1)),4));

                u_trj_opt = u_hor;
                s_trj_opt = x_hor(idx_s,:);

                Cm1 = 17303/2;
                Cm2 = 175;
                Cr0 = 120;
                Cr2 =0.5*1.225*0.35*2.5;
                % dove X0 è plantstate
                v_x = X0(idx_vx);
                D = u_trj_opt(1,1);
                Fx_r_cmd  = (Cm1*D-Cm2*u_hor(1,1)*v_x-Cr0-Cr2*v_x^2)
                delta_cmd = u_trj_opt(2,1);

                % TODO add GP
                mux_h      = x_hor(1:6,:);

                %[mu_d0, s2_d0] = obj.predict(z_phys0);  
                %obj.mu_d_last  = mu_d0;
                %obj.s2_d_last  = s2_d0;

                Sigma_x0=[0;0;0];
                Sigma0      = diag(Sigma_x0); % sigma iniziale sullo stato del veicolo
                Sigma_w_proc= diag(obj.Sigma_w);
                Sigma_gp1   = zeros(3,3);

                %                Sigma_seq = cell(Np+1,1);
                %                Sigma_seq{1} = Sigma0;

                % for k = 1:Np
                %    Sigma_d_k = Sigma_w_proc;
                %     %A_k = A_seq{k};
                %     %Sigma_seq{k+1} = A_k * Sigma_seq{k} * A_k' + obj.Bd * Sigma_d_k * obj.Bd.';
                %     Sigma_seq{k+1} = Sigma_d_k;
                % end

                Sx_h = zeros(Np+1, nx-1);
                %                for k = 1:Np+1
                %                    Sx_h(k,:) = diag(Sigma_seq{k}).';
                %                end

                % Salva per uso interno/output
                obj.mux_h          = mux_h;
                obj.Sx_h           = Sx_h;
                obj.last_opt_s_trj = s_trj_opt;
                obj.last_opt_u_trj = u_trj_opt;
                obj.last_full_state = x_hor;


            
            end

        end

        function [Xhor, Uhor] = warmstart_shift(obj,Xprev, Uprev, x0, Ts, Ltrack, idx_yaw, idx_s)
            % Xprev: nx x (N+1)  (soluzione/guess precedente)
            % Uprev: nu x N      (soluzione/guess precedente)
            % x0   : nx x 1      (stato reale da Simulink)
            % Ts   : sample time
            % Ltrack: lunghezza pista (ref.s(end) o tl)
            % idx_yaw: indice yaw/phi nello stato
            % idx_s  : indice progress s/theta nello stato

            [nx, Np1] = size(Xprev);
            [nu, N]   = size(Uprev);
            assert(Np1 == N+1);

            Xhor = zeros(nx, N+1);
            Uhor = zeros(nu, N);

            % 1) ancora al reale
            Xhor(:,1) = x0;

            % 2) shift input: u_0^{guess} = u_1^{prev}
            if N >= 2
                Uhor(:,1) = Uprev(:,2);
            else
                Uhor(:,1) = Uprev(:,1);
            end

            % 3) shift interno
            for j = 2:N-1
                Xhor(:,j) = Xprev(:,j+1);
                Uhor(:,j) = Uprev(:,j+1);
            end

            % 4) ultimo blocco
            Xhor(:,N)   = Xprev(:,N+1);
            Uhor(:,N)   = Uprev(:,N);     % replica ultimo input

            % --- warmstart_shift tail ---
            Xhor(:,N+1) = obj.oneStepPredict(Xhor(:,N), Uhor(:,N), Ts);
           
            % 6) unwrap yaw (evita salto ±pi)
            dpsi = Xhor(idx_yaw,1) - Xhor(idx_yaw,2);
            if dpsi > pi
                Xhor(idx_yaw,2:end) = Xhor(idx_yaw,2:end) + 2*pi;
            elseif dpsi < -pi
                Xhor(idx_yaw,2:end) = Xhor(idx_yaw,2:end) - 2*pi;
            end

            % 7) unwrap s/theta (evita salto giro)
            ds = Xhor(idx_s,1) - Xhor(idx_s,2);
            if ds < -0.75*Ltrack
                Xhor(idx_s,2:end) = Xhor(idx_s,2:end) - Ltrack;
            elseif ds > 0.75*Ltrack
                Xhor(idx_s,2:end) = Xhor(idx_s,2:end) + Ltrack;
            end
        end

        function xnext = oneStepPredict(obj,x, u, Ts)
            % Qui puoi:
            % - usare la tua discretizzazione (Ad,Bd,gd),
            % - oppure chiamare SimTimeStep se hai quella funzione disponibile.
            %
            % ESEMPIO: se vuoi usare SimTimeStep (come ETH):
            xnext = obj.SimTimeStep(x, u, Ts)'; 
        end


        function xp=SimTimeStep(obj,x,u,Ts)
            %x state
            %u input
            %Ts sampling time
            x0=x;

            [~,inivt]=ode45(@(t,x)obj.fx_bicycle(t,x,u),[0 Ts],x0);
            xp=inivt(end,:);
        end

            function xdot=fx_bicycle(obj,t,x,u)
            Cm1 = 17303/2;
            Cm2 = 175;
            Cr0 = 120;
            Cr2 =0.5*1.225*0.35*2.5;

            B_r = 13;
            C_r = 2;
            D_r = 1.9*obj.Fz_rear;
            B_f = 13;
            C_f = 2;
            D_f = 2*obj.Fz_front;
            m = obj.m;
            Iz  = 2300;
            l_f = obj.L_f;
            l_r = obj.L_r;
        


                phi   =x(3);
                v_x     =x(4);
                v_y     =x(5);
                omega   =x(6);
                D     =u(1);
                delta =u(2);


                alpha_f = -atan2(l_f*omega + v_y,abs(v_x))+delta;
                alpha_r =  atan2(l_r*omega - v_y,abs(v_x));

                F_fy = D_f*sin(C_f*atan(B_f*alpha_f));
                F_ry = D_r*sin(C_r*atan(B_r*alpha_r));

                F_rx = (Cm1*D-Cm2*D*v_x-Cr0-Cr2*v_x^2);

                xdot=[v_x*cos(phi) - v_y*sin(phi);
                    v_y*cos(phi) + v_x*sin(phi);
                    omega;
                    1/m*(F_rx - F_fy*sin(delta) + m*v_y*omega);
                    1/m*(F_ry + F_fy*cos(delta) - m*v_x*omega);
                    1/Iz*(F_fy*l_f*cos(delta)- F_ry*l_r);
                    u(3)];

            end


        function localUpdateGi_IMPO(obj)
            % Aggiorna Gy_MPC(1,1)=g1 usando la COLONNA di Nw (n_{j,i})
            % Coerente con IMPO-1: g2 = 0 (assumed solo su s)

            if ~evalin('base','exist(''Nw'',''var'')'), return; end
            Nw = evalin('base','Nw');

            if isempty(Nw) || obj.id < 1 || obj.id > size(Nw,2)
                return;
            end

            % q_{j1}: se vuoi rigoroso, usa un vettore per-veicolo.
            % Se non esiste, assume tutti uguali a obj.Qy_MPC(1,1).
            if evalin('base','exist(''q1_all'',''var'')')
                q1_all = evalin('base','q1_all');  % Mx1
            else
                q1_all = obj.Qy_MPC(1,1) * ones(size(Nw,1),1);
            end

            n_col_i = Nw(:, obj.id);     % n_{j,i}
            idxOi   = (n_col_i > 0);     % O_i

            if ~any(idxOi)
                obj.Gy_MPC(1,1) = 0;
                obj.Gy_MPC(2,2) = 0;
                return;
            end

            term1 = sum( n_col_i(idxOi) .* q1_all(idxOi) );

            n_set = 0.2;
            term2 = sum( n_set * q1_all(idxOi) );   % NOTA: senza n_col_i

            g1 = max(term1, term2);

            obj.Gy_MPC(1,1) = g1/10;
            obj.Gy_MPC(2,2) = 0;   % IMPO-1: no assumed laterale
            fprintf('g1= %d\n',g1)
        end

        function debugPrintMPC(obj, s_ref_trj, s_ass_trj, s_trj, e_c_trj, u_trj, ...
                J_track, J_u, J_ass, x_ref_trj, x_pred_trj)
            t_now = getCurrentTime(obj);
            J_tot = J_track + J_u + J_ass;

            fprintf('\n========== MPC DEBUG veh-%d @ t = %.3f s ==========\n', ...
                obj.id, t_now);
            fprintf('J_tot = %.3f   (J_track = %.5f,  J_u = %.5f,  J_ass = %.5f)\n', ...
                J_tot, J_track, J_u, J_ass);

            Np = numel(s_trj);

            fprintf('k |    s_ref    s_ass    s_pred      e_c      Fx    delta_deg   e_s_ref   e_s_ass\n');
            fprintf('-----------------------------------------------------------------------------------\n');

            for k = 1:Np
                s_ref_k = s_ref_trj(k);
                if k <= numel(s_ass_trj)
                    s_ass_k = s_ass_trj(k);
                else
                    s_ass_k = NaN;
                end
                s_k   = s_trj(k);
                ec_k  = e_c_trj(k);
                Fx_k  = u_trj(k,1);
                del_k = rad2deg(u_trj(k,2));

                e_s_ref  = s_k - s_ref_k;
                e_s_ass  = s_k - s_ass_k;

                fprintf('%2d | %8.3f %8.3f %8.3f %8.3f %8.1f %10.3f %9.3f %9.3f\n', ...
                    k, s_ref_k, s_ass_k, s_k, ec_k, Fx_k, del_k, e_s_ref, e_s_ass);
            end

            if nargin >= 11 && ~isempty(x_ref_trj) && ~isempty(x_pred_trj)
                Ex = x_pred_trj - x_ref_trj;   % N x 6

                e_X    = Ex(:,1);
                e_Y    = Ex(:,2);
                e_psi  = Ex(:,3);
                e_vx   = Ex(:,4);
                e_vy   = Ex(:,5);
                e_om   = Ex(:,6);

                e_pos  = sqrt(e_X.^2 + e_Y.^2);

                fprintf('\n--- State tracking errors (predicted x_k vs x_ref_k) ---\n');
                fprintf('Summary over horizon k=1..%d:\n', Np);
                fprintf('  max|e_pos|   = %.4f m\n',  max(abs(e_pos)));
                fprintf('  max|e_vx|    = %.4f m/s\n',max(abs(e_vx)));
                fprintf('  max|e_vy|    = %.4f m/s\n',max(abs(e_vy)));
                fprintf('  max|e_psi|   = %.4f rad (%.2f deg)\n', ...
                    max(abs(e_psi)), max(abs(rad2deg(e_psi))));
                fprintf('  max|e_omega| = %.4f rad/s\n',max(abs(e_om)));

                fprintf('\nDettaglio per k:\n');
                fprintf('k |   e_X      e_Y    e_pos    e_psi_deg    e_vx      e_vy     e_omega\n');
                fprintf('-----------------------------------------------------------------------\n');
                for k = 1:Np
                    fprintf('%2d | %8.3f %8.3f %8.3f %11.3f %8.3f %8.3f %9.3f\n', ...
                        k, ...
                        e_X(k), e_Y(k), e_pos(k), rad2deg(e_psi(k)), ...
                        e_vx(k), e_vy(k), e_om(k));
                end
            end
        end

        function alpha = speedScalingFromS(obj, s_vec)
            % Restituisce un vettore alpha(s) con la stessa size di s_vec
            %  - alpha = 1               per s <= s_vscale_start
            %  - alpha = v_scale_min     per s >= s_vscale_end
            %  - alpha in [v_scale_min,1] lineare tra i due
            %
            % Se use_speed_scaling = false, restituisce tutti 1.

            alpha = ones(size(s_vec));

            if ~obj.use_speed_scaling
                return;
            end

            s0   = obj.s_vscale_start;
            s1   = obj.s_vscale_end;
            amin = obj.v_scale_min;

            if s1 <= s0
                % Caso "step": se s1 <= s0, allora tutto oltre s0 viene scalato a amin
                alpha(s_vec >= s0) = amin;
                return;
            end

            % Zona di rampa
            idx_ramp = (s_vec > s0) & (s_vec < s1);
            idx_low  = (s_vec >= s1);

            % Per s >= s1: fattore minimo
            alpha(idx_low) = amin;

            % Per s in (s0,s1): rampa lineare 1 -> amin
            if any(idx_ramp)
                t = (s_vec(idx_ramp) - s0) ./ (s1 - s0);   % in [0,1]
                alpha(idx_ramp) = 1 - (1 - amin) .* t;
            end
        end

        function v_ref = desiredSpeedFromS(obj, s_vec)
            % Versione semplice a soglie:
            % - se s <= s_thr_slow      -> v_des_leader
            % - se s > s_thr_slow & 
            %       s <= s_thr_slow1    -> v_des_leader_slow
            % - se s > s_thr_slow1      -> v_des_leader_slow1
            %
            % NESSUNA RAMPA, solo IF sulle soglie.
        
            s = s_vec(:);                    % colonna
            v_ref = zeros(size(s));
        
            s1 = obj.s_thr_slow;      % prima soglia
            s2 = obj.s_thr_slow1;     % seconda soglia
            v0 = obj.v_des_leader;        % velocità "alta"
            v1 = obj.v_des_leader_slow;   % velocità intermedia
            v2 = obj.v_des_leader_slow1;  % velocità bassa
        
            % --- Prima della prima soglia: velocità v0 ---
            idx0 = (s <= s1);
            v_ref(idx0) = v0;
        
            % --- Tra la prima e la seconda soglia: velocità v1 ---
            idx1 = (s > s1) & (s <= s2);
            v_ref(idx1) = v1;
        
            % --- Dopo la seconda soglia: velocità v2 ---
            idx2 = (s > s2);
            v_ref(idx2) = v2;
        
            % Clamp ai limiti veicolo
            v_ref = min(max(v_ref, obj.vx_min), obj.vx_max);
        end


        %% Ancillary LQR su [vx,vy,omega]
        function K = localDesignAncillaryK(obj, x_op, u_op)
            nx  = 6;
            nu  = 2;
            eps = 1e-5;
            
            A_x = zeros(nx,nx);
            B_u = zeros(nx,nu);
            
            for i = 1:nx
                dx      = zeros(nx,1);
                dx(i)   = eps;
                x_fwd   = x_op + dx;
                x_back  = x_op - dx;
                
                f_fwd = alg.f_nom_next_Fx_frontOnly(x_fwd, u_op, obj.Ts_MPC, obj.par_nom);
                f_back= alg.f_nom_next_Fx_frontOnly(x_back, u_op, obj.Ts_MPC, obj.par_nom);
                
                A_x(:,i) = (f_fwd - f_back) / (2*eps);
            end
            
            for j = 1:nu
                du      = zeros(nu,1);
                du(j)   = eps;
                u_fwd   = u_op + du;
                u_back  = u_op - du;
                
                f_fwd = alg.f_nom_next_Fx_frontOnly(x_op, u_fwd, obj.Ts_MPC, obj.par_nom);
                f_back= alg.f_nom_next_Fx_frontOnly(x_op, u_back, obj.Ts_MPC, obj.par_nom);
                
                B_u(:,j) = (f_fwd - f_back) / (2*eps);
            end
            
            idx   = [4 5 6];
            A_red = A_x(idx, idx);
            B_red = B_u(idx, :);
            
            Q_red = obj.Qx(idx, idx);
            R_red = obj.Ru;
            
            K_full = zeros(2,nx);
            try
                [K_red,~,~] = dlqr(A_red, B_red, Q_red, R_red);
                K_full(:, idx) = K_red;
                obj.K_last_valid = K_full;
                K = K_full;
            catch
                warning('[GRP_DMPC] dlqr fallito; uso K_last_valid.');
                K = obj.K_last_valid;
            end
        end
        
       
        function [X, U, dU, exitflag,info] = build_solve_QP(obj, Xhor, Uhor, x0, u_prev,s_ref_seq)
        
        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
        % For each stage in the horizon compute the necessary system and cost %%%%%
        % matricies and safe them in a array of structs 'stage' %%%%%%%%%%%%%%%%%%%
        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
        
 
        % init stage struct
        horizon = struct([]);
        %% Generate MPCC problem
        % initial state (including previus input for input rate cost)
        
        % state is augmented by the inputs and rate inputs are introduced to
        % formulate rate input costs and constraints while retaining a block
        % spares formulation
        % given x_k+1 = A x_k + B u_k
        % do the following state augmentation
        % s_k = [x_k,u_k-1], v_k = du_k
        % with the following linear system
        % s_k+1 = [A B;0 I] s_k + [B;I] v_k
        lane_margin = 0;
        isclosed = false;


        borders = obj.world_make_borders_from_theta(obj.ref, Xhor, ...
             obj.Np, ...
            obj.road_width, lane_margin, isclosed);

        
        horizon(1).x0 = x0;
        horizon(1).u0 = u_prev;
       
        for i = 1:obj.Np
            % s_ref_seq deve essere passato a build_solve_QP
            s_ref_i     = s_ref_seq(i);                 % i=1..Np
            vtheta_ref  = obj.desiredSpeedFromS(s_ref_i);

            Xk = Xhor(:,i);
            Uk = Uhor(:,i);
            % generate quadratic state(-input) cost
            horizon(i).Qk = obj.costScale*obj.generateH(Xk,i,vtheta_ref);
            % quadratic rate input cost 
            %stage(i).Rk = costScale*2*diag([obj.rdD; obj.rdDelta; obj.rdVtheta]);
            horizon(i).Rk = obj.costScale*2*diag([obj.rdD; obj.rdDelta; obj.rdVtheta]);
        
            % linear state(-input) cost
            horizon(i).fk = obj.costScale*obj.generatef(Xk,i,vtheta_ref);
            % linearized dynamics
            [horizon(i).Ak,horizon(i).Bk,horizon(i).gk] = obj.getEqualityConstraints(Xk,Uk);
            % linearized track constraints
            [horizon(i).Ck, horizon(i).ug, horizon(i).lg] = obj.getInequalityConstraints(borders(max(i-1,1),:));
            % bounds
            [horizon(i).lb, horizon(i).ub] = obj.getBounds();
        end

        % terminal stage
        i = obj.Np+1; 
        s_ref_N     = s_ref_seq(i);
        vtheta_ref  = obj.desiredSpeedFromS(s_ref_N);
        Xk = Xhor(:,i);
        % generate quadratic state(-input) cost
        horizon(i).Qk = obj.costScale*obj.generateH(Xk,i,vtheta_ref);
        % quadratic rate input cost 
        horizon(i).Rk = obj.costScale*2*diag([obj.rdD; obj.rdDelta; obj.rdVtheta]);
        % linear state(-input) cost
        horizon(i).fk = obj.costScale*obj.generatef(Xk,i,vtheta_ref);
        % linearized track constraints
        [horizon(i).Ck, horizon(i).ug, horizon(i).lg] = obj.getInequalityConstraints(borders(i-1,:));
        % bounds
        [horizon(i).lb, horizon(i).ub] = obj.getBounds();
        %% Call solver interface
        % quadprog interface (replace quadprog with a better solver if possible)
        [X,U,dU,info] = obj.QuadProgInterface(horizon,Xhor,Uhor);
        exitflag=info.exitflag;
        end
        
% ============================================================
%   COST TERMS (WORLD)  -  drop-in replacement "1 a 1"
% ============================================================

% ------------------------------------------------
% GENERATING Q
% ------------------------------------------------
function Qk = generateH(obj, Xk, i,vtheta_ref)
    idx_om = 6;
    % get linearized contouring and lag errors
    Qtilde = obj.generateQtilde(Xk, i);

    % add omega regularization
    if i == obj.Np+1
        Qtilde(idx_om, idx_om) = obj.qOmegaNmult * obj.qOmega;
    else
        Qtilde(idx_om, idx_om) = obj.qOmega;
    end

    % make Qtilde symetric (not symetric due to numerical issues)
    Qtilde = 0.5 * (Qtilde + Qtilde');

    % Qk = contouring-lag error and real-input cost
    Qk = 2 * blkdiag(Qtilde, diag([obj.rD, obj.rDelta, obj.rVtheta]));

    %disp(obj.invTu)
    % scale cost
    Qk = blkdiag(obj.invTx, obj.invTu) * Qk * blkdiag(obj.invTx, obj.invTu) ...
       + 1e-12 * eye(10);
end

% ------------------------------------------------
% compute linear contouring and lag errors (Gauss-Newton Hessian)
% ------------------------------------------------
function Qtilde = generateQtilde(obj, Xk, i)

    % if i == obj.Np+1
    %     Q = diag([obj.qCNmult * obj.qC, obj.qL]);
    % else
    %     Q = diag([obj.qC, obj.qL]);
    % end

    if i==obj.Np+1
        Q = diag([obj.qCNmult*obj.qC, obj.qL, obj.qPsiNmult*obj.qPsi]);
    else
        Q = diag([obj.qC, obj.qL, obj.qPsi]);
    end

    % --- progress variable = s (metri) ---
    L = obj.ref.s(end);
    s_virt = max(min(Xk(7), L), 0);

    x_phys = Xk(1);
    y_phys = Xk(2);

    % gradienti errori (WORLD): Je = [∇eC; ∇eL]
    [grad_eC, grad_eL] = obj.getErrorGradient_world(s_virt, x_phys, y_phys);


    % ---- grad ePsi = d/dx [phi - phi_ref(s)] ----
    [~, kappa] = obj.refHeadingFromS(s_virt);
    grad_ePsi  = [0 0 1 0 0 0 -kappa];   % [x y yaw vx vy om s]


    %errorgrad = [grad_eC; grad_eL];          % 2 x nx
    % ---- Je (3 x nx) ----
    errorgrad = [grad_eC;
        grad_eL;
        grad_ePsi];

    % ---- Gauss-Newton Hessian ----
    Qtilde    = errorgrad' * Q * errorgrad;  % nx x nx
end
% ------------------------------------------------
% GENERATING f  (linear term consistent with your previous algebra)
% ------------------------------------------------
function f = generatef(obj, Xk, i,vtheta_ref)


    nx=7;
    nu=3;
    idx_s = 7;
    idx_u3 = nx + 3; 

    % --- progress variable = s (metri) ---
    L = obj.ref.s(end);
    s_virt = max(min(Xk(idx_s), L), 0);

    x_phys   = Xk(1);
    y_phys   = Xk(2);
    yaw_phys = Xk(3);

    % errors + gradients (WORLD)
    [eC, eL] = obj.getErrors_world(s_virt, x_phys, y_phys);
    
    % ---- ePsi = wrap(yaw - phi_ref(s)) ----
    [phi_ref, kappa] = obj.refHeadingFromS(s_virt);
    ePsi = atan2(sin(yaw_phys - phi_ref), cos(yaw_phys - phi_ref));
    e = [eC; eL; ePsi];

    % ---- gradienti ----
    [grad_eC, grad_eL] = obj.getErrorGradient_world(s_virt, x_phys, y_phys);
    grad_ePsi = [0 0 1 0 0 0 -kappa];

    grad_e = [grad_eC;
        grad_eL;
        grad_ePsi];   % 3 x nx
    
    %grad_e = [grad_eC; grad_eL]; % 2 x nx

    % if i == obj.Np+1
    %     Q = diag([obj.qCNmult * obj.qC, obj.qL]);
    % else
    %     Q = diag([obj.qC, obj.qL]);
    % end
    if i==obj.Np+1
        Q = diag([obj.qCNmult*obj.qC, obj.qL, obj.qPsiNmult*obj.qPsi]);
    else
        Q = diag([obj.qC, obj.qL, obj.qPsi]);
    end

    % ---- stessa tua formula per f_x (1 a 1) ----
    % fx is 1 x nx (row)
    fx = 2 * (e' * Q * grad_e) - 2 * (Xk' * (grad_e' * Q * grad_e));

    % --- costruisci fT con dimensione nx+nu (10) ---
    fT = [fx, zeros(1, nu)];   % 1 x 10
    w = obj.rVtheta;
    fT(idx_u3) = fT(idx_u3) - 2*w*vtheta_ref;

    f = fT';
    f = blkdiag(obj.invTx, obj.invTu) * f;
end

% ------------------------------------------------
% WORLD: compute (eC,eL) using reference pose from world
% (replaces getErrors(pathinfo,theta,...))
% ------------------------------------------------
function [eC, eL] = getErrors_world(obj, s_virt, x_phys, y_phys)

    [XYv, phi] = world.pose_from_s(obj.ref, s_virt); % min required outputs

    x_virt = XYv(1);
    y_virt = XYv(2);

    Dx = x_phys - x_virt;
    Dy = y_phys - y_virt;

    sin_phi = sin(phi);
    cos_phi = cos(phi);

    % === IDENTICO al tuo getErrors ma riscritto con Dx,Dy ===
    % tuo codice:
    % eC = -sin*(x_virt - x) + cos*(y_virt - y)
    % eL =  cos*(x_virt - x) + sin*(y_virt - y)
    %
    % con Dx = x - x_virt, Dy = y - y_virt:
    eC =  sin_phi * Dx - cos_phi * Dy;
    eL = -cos_phi * Dx - sin_phi * Dy;
end

% ------------------------------------------------
% WORLD: gradients of eC,eL w.r.t [x y ... s]
% (replaces getErrorGradient + getderror_dtheta chain)
% ------------------------------------------------
function [grad_eC, grad_eL] = getErrorGradient_world(obj, s_virt, x_phys, y_phys)

    [deC_ds, deL_ds, cos_phi, sin_phi] = obj.getderror_ds_world(s_virt, x_phys, y_phys);

    % same structure as original:
    grad_eC = [ sin_phi, -cos_phi, zeros(1, obj.nx-3), deC_ds ];
    grad_eL = [-cos_phi, -sin_phi, zeros(1, obj.nx-3), deL_ds ];
end

% ------------------------------------------------
% WORLD: deC/ds, deL/ds using world.pose_from_s()
% Algebraic equivalent of old getderror_dtheta,
% but with progress variable s and dphi/ds = kappa.
% ------------------------------------------------
function [deC_ds, deL_ds, cos_phi, sin_phi] = getderror_ds_world(obj, s_virt, x_phys, y_phys)

    % pose reference from world
    % must return: XY, phi, t_hat (dp/ds), ~, kappa (dphi/ds)
    [XYv, phi, t_hat, ~, kappa] = world.pose_from_s(obj.ref, s_virt);

    x_virt = XYv(1);
    y_virt = XYv(2);

    Dx = x_phys - x_virt;
    Dy = y_phys - y_virt;

    cos_phi = cos(phi);
    sin_phi = sin(phi);

    dx_ds = t_hat(1);      % dx_r/ds
    dy_ds = t_hat(2);      % dy_r/ds

    % dphi/ds: use kappa, else finite diff
    if isempty(kappa) || ~isfinite(kappa)
        ds_eps = max(1e-3, 0.25 * obj.ref.ds);
        L = obj.ref.s(end);

        sp = min(max(s_virt + ds_eps, 0), L);
        sm = min(max(s_virt - ds_eps, 0), L);

        [~, phi_p] = world.pose_from_s(obj.ref, sp);
        [~, phi_m] = world.pose_from_s(obj.ref, sm);

        dphi_ds = obj.wrapToPi_local(phi_p - phi_m) / (2 * ds_eps);
    else
        dphi_ds = kappa;
    end

    % --- closed-form derivatives (matches the expanded old matrix form) ---
    deC_ds = dphi_ds * (Dx*cos_phi + Dy*sin_phi) + (dy_ds*cos_phi - dx_ds*sin_phi);
    deL_ds = dphi_ds * (-Dy*cos_phi + Dx*sin_phi) + (dx_ds*cos_phi + dy_ds*sin_phi);
end

% ------------------------------------------------
% small helper (in case wrapToPi isn't available)
% ------------------------------------------------
function a = wrapToPi_local(obj, a)
    % keep signature compatible with obj method
    a = mod(a + pi, 2*pi) - pi;
end

        
        % EQUALITY CONSTRAINTS
        function [Ak,Bk,gk] = getEqualityConstraints(obj,Xk,Uk) 
        
            nx = obj.nx;
            nu = obj.nu;
            % linearize and discretize nonlinear bicycle model
            [Ad, Bd, gd]=obj.DiscretizedLinearizedModel(Xk,Uk,obj.Ts_MPC);
            % constructing augmented system with state-input scaling
            Ak = [obj.Tx*Ad*obj.invTx obj.Tx*Bd*obj.invTu; zeros(nu,nx) eye(nu)];
            Bk = [obj.Tx*Bd*obj.invTu;eye(nu)];
            gk = [obj.Tx*gd;zeros(nu,1)];
            
        end
        
        % INEQUALITY CONSTRAINTS
        function [Ck, ug, lg] = getInequalityConstraints(obj,border)
            nx = obj.nx;
            nu = obj.nu;
            x1=border(1);
            y1=border(2);
            x2=border(3);
            y2=border(4);
            
            % numerator and denominator of slope of border. m = - (x2-x1)/(y2-y1)
            numer=-(x2-x1);
            denom=(y2-y1);
        
            dbmax=max(numer*x1-denom*y1,numer*x2-denom*y2);
            dbmin=min(numer*x1-denom*y1,numer*x2-denom*y2);
        
            Ck=zeros(1,nx+nu);
            Ck(1,1:2)=[numer -denom];
            ug= dbmax;
            lg= dbmin;
            
            Ck = Ck*blkdiag(obj.invTx,obj.invTu);

        end
        
        % BOUNDS
        function [lb, ub]=getBounds(obj)        
            lb = obj.bounds(:,1);
            ub = obj.bounds(:,2);
        end


        function [Ad, Bd, gd]=DiscretizedLinearizedModel(obj,Xbar_k,Ubar_k,Ts)
        % returns the discretized, linearized model about (Xbar_k,Ubar_k)
        % s.t. x(k+1) = Ad*x(k) + Bd*u(k) + gd
        %
        % Ad: [nx]x[nx], Bd: [nx]x[nu], gd: [nx]x[1]

        Np  = obj.Np;  nx = obj.nx;  nu = obj.nu;

        idx_x = 1;  idx_y = 2;  idx_p = 3;  
        idx_vx = 4;  idx_vy = 5;  idx_om = 6;  idx_s = 7;  


            sx=obj.nx-1;
            su=obj.nu-1;
        
            Cm1 = 17303/2;
            Cm2 = 175;
            Cr0 = 120;
            Cr2 =0.5*1.225*0.35*2.5;

            B_r = 13;
            C_r = 2;
            D_r = 1.9*obj.Fz_rear;
            B_f = 13;
            C_f = 2;
            D_f = 2*obj.Fz_front;
            m = obj.m;
            Iz  = 2300;
            l_f = obj.L_f;
            l_r = obj.L_r;
        
            
            phi   =Xbar_k(idx_p);
            v_x     =Xbar_k(idx_vx);
            v_y     =Xbar_k(idx_vy);
            omega   =Xbar_k(idx_om);
            
            
            D      = Ubar_k(1);
            delta  = Ubar_k(2);
            vtheta = Ubar_k(3);
            
            if(v_x < 0.5)
                v_x = v_x;
                v_y = 0;
                omega = 0;
                delta = 0;
    	        if(v_x < 0.3)
                    v_x = 0.3;
                end
            end
            
            alpha_f = -atan2(l_f*omega + v_y,v_x)+delta;
            alpha_r =  atan2(l_r*omega - v_y,v_x);
        
            F_fy = D_f*sin(C_f*atan(B_f*alpha_f));
            F_ry = D_r*sin(C_r*atan(B_r*alpha_r));
        
            F_rx = (Cm1*D-Cm2*D*v_x-Cr0-Cr2*v_x^2);
        
            f=[v_x*cos(phi) - v_y*sin(phi);
               v_y*cos(phi) + v_x*sin(phi);
               omega;
               1/m*(F_rx - F_fy*sin(delta) + m*v_y*omega);
               1/m*(F_ry + F_fy*cos(delta) - m*v_x*omega);
               1/Iz*(F_fy*l_f*cos(delta)- F_ry*l_r)];
           
            %% Derivatives of the force laws
           % F_rx
           dFrx_dvx = -Cm2*D - 2*Cr2*v_x;
           dFrx_dD  = Cm1 - Cm2*v_x;
           % F_ry
           dFry_dvx = ((B_r*C_r*D_r*cos(C_r*atan(B_r*alpha_r)))/(1+B_r^2*alpha_r^2))...
                     *(-(l_r*omega - v_y)/((-l_r*omega + v_y)^2+v_x^2));
                 
           dFry_dvy = ((B_r*C_r*D_r*cos(C_r*atan(B_r*alpha_r)))/(1+B_r^2*alpha_r^2))...
                     *((-v_x)/((-l_r*omega + v_y)^2+v_x^2));
                 
           dFry_domega = ((B_r*C_r*D_r*cos(C_r*atan(B_r*alpha_r)))/(1+B_r^2*alpha_r^2))...
                     *((l_r*v_x)/((-l_r*omega + v_y)^2+v_x^2));
           % F_fy 
           
           dFfy_dvx =     (B_f*C_f*D_f*cos(C_f*atan(B_f*alpha_f)))/(1+B_f^2*alpha_f^2)...
                         *((l_f*omega + v_y)/((l_f*omega + v_y)^2+v_x^2));
                     
           dFfy_dvy =     (B_f*C_f*D_f*cos(C_f*atan(B_f*alpha_f)))/(1+B_f^2*alpha_f^2)...
                         *(-v_x/((l_f*omega + v_y)^2+v_x^2));
                     
           dFfy_domega =    (B_f*C_f*D_f*cos(C_f*atan(B_f*alpha_f)))/(1+B_f^2*alpha_f^2)...
                         *((-l_f*v_x)/((l_f*omega + v_y)^2+v_x^2));
                     
           dFfy_ddelta =  (B_f*C_f*D_f*cos(C_f*atan(B_f*alpha_f)))/(1+B_f^2*alpha_f^2); 
           %% 
           % f1 = v_x*cos(phi) - v_y*sin(phi);
           df1_dphi = -v_x*sin(phi) - v_y*cos(phi);
           df1_dvx  = cos(phi);
           df1_dvy  = -sin(phi);
           
           % f2 = v_y*cos(phi) + v_x*sin(phi);
           df2_dphi = -v_y*sin(phi) + v_x*cos(phi);
           df2_dvx  = sin(phi);
           df2_dvy  = cos(phi);
           
           % f3 = omega;
           df3_domega = 1;
           
           % f4 = 1/m*(F_rx - F_fy*sin(delta) + m*v_y*omega);
           df4_dvx     = 1/m*(dFrx_dvx - dFfy_dvx*sin(delta));
           df4_dvy     = 1/m*(           - dFfy_dvy*sin(delta)     + m*omega);
           df4_domega = 1/m*(           - dFfy_domega*sin(delta) + m*v_y);
           df4_dD      = 1/m*     dFrx_dD;
           df4_ddelta  = 1/m*(           - dFfy_ddelta*sin(delta)  - F_fy*cos(delta));
           
           % f5 = 1/m*(F_ry + F_fy*cos(delta) - m*v_x*omega);
           df5_dvx     = 1/m*(dFry_dvx     + dFfy_dvx*cos(delta)     - m*omega);
           df5_dvy     = 1/m*(dFry_dvy     + dFfy_dvy*cos(delta));   
           df5_domega = 1/m*(dFry_domega + dFfy_domega*cos(delta) - m*v_x);
           df5_ddelta  = 1/m*(               dFfy_ddelta*cos(delta)  - F_fy*sin(delta));
           
           % f6 = 1/Iz*(F_fy*l_f*cos(delta)- F_ry*l_r)
           df6_dvx     = 1/Iz*(dFfy_dvx*l_f*cos(delta)     - dFry_dvx*l_r);
           df6_dvy     = 1/Iz*(dFfy_dvy*l_f*cos(delta)     - dFry_dvy*l_r);
           df6_domega = 1/Iz*(dFfy_domega*l_f*cos(delta) - dFry_domega*l_r);
           df6_ddelta  = 1/Iz*(dFfy_ddelta*l_f*cos(delta)  - F_fy*l_f*sin(delta));
           
            % Jacobians
            
            Ac=[0 0  df1_dphi        df1_dvx         df1_dvy        0          ;
                0 0  df2_dphi        df2_dvx         df2_dvy        0          ;
                0 0  0               0               0              df3_domega;
                0 0  0               df4_dvx         df4_dvy        df4_domega;
                0 0  0               df5_dvx         df5_dvy        df5_domega;
                0 0  0               df6_dvx         df6_dvy        df6_domega];
            
            Bc=[0         0           ;
                0         0           ;
                0         0           ;
                df4_dD    df4_ddelta  ;
                0         df5_ddelta  ;
                0         df6_ddelta  ];
            
        
            
        gc=f-Ac*Xbar_k(1:sx)-Bc*Ubar_k(1:su);
        
        Bc_aug=[Bc gc];
        
        %discretize
        
        % see report for proof of following method
        tmp = expm([Ac Bc_aug; zeros(su+1,sx+su+1)]*Ts);
        
        Ad = zeros(sx+1,sx+1);
        Bd = zeros(sx+1,su+1);
        gd = zeros(sx+1,1);
        Ad(1:sx,1:sx) =tmp(1:sx,1:sx);
        Bd(1:sx,1:su) =tmp(1:sx,sx+1:sx+su);
        gd(1:sx) =tmp(1:sx,sx+su+1);
        
        % following to avoid numerical errors
        Ad(end,end)=1;
        Bd(end,end)=Ts;
        
        % in fact, the above can be done using only the physical states/inputs, 
        % then can add    Ad(end+1,end+1)=1; Bd(end+1,end+1)=Ts; 
 
        end

        function borders = world_make_borders_from_theta(obj,ref, Xhor, N, road_width, lane_margin, is_closed)
            % Crea borders [N x 4] = [Lx Ly Rx Ry] usando ref WORLD e theta nominale in Xhor.
            %
            % ref: struct WORLD (ref.s, ref.XY, ref.phi, ref.n)
            % Xhor: [nx x (N+1)] traiettoria nominale (x0..xN)
            % idx_theta: indice dello stato theta/s dentro Xhor
            % N: horizon length
            % road_width: larghezza corsia/pista [m]
            % lane_margin: margine per lato [m] (opzionale)
            % is_closed: true se pista chiusa (wrap su ref.s(end))

            if nargin < 7, is_closed = true; end
            if nargin < 6 || isempty(lane_margin), lane_margin = 0.0; end

            halfW = road_width/2 - lane_margin;
            if halfW <= 0
                error('halfW <= 0: road_width troppo piccolo o lane_margin troppo grande');
            end

            Ltot = ref.s(end);
            borders = zeros(N,4);
            idx_s = 7;


            % Nota: usiamo x1..xN (come ETH), quindi colonne 2..N+1 di Xhor
            for k = 1:N
                s_k = Xhor(idx_s, k+1);

                if is_closed
                    s_k = mod(s_k, Ltot);
                else
                    s_k = min(max(s_k, ref.s(1)), ref.s(end));
                end

                [XYc, ~, ~, n] = world.pose_from_s(ref, s_k);  % n = normale verso destra

                PR = XYc + halfW * n;   % right border point
                PL = XYc - halfW * n;   % left  border point

                borders(k,:) = [PL(1) PL(2) PR(1) PR(2)];
            end
        end


        function [ X,U,dU ,info ] = QuadProgInterface(obj,stage,xhor,uhor)
        nx = obj.nx;
        nu = obj.nu;
        ng = 2;
        nz = nx+2*nu;
        nxu = nx+nu;
        N = obj.Np;
        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
        H = zeros(nz*N+nxu,nz*N+nxu);
        f = zeros(nz*N+nxu,1);
        for i = 1:N+1
            if i<N+1
                H_i = blkdiag(stage(i).Qk,stage(i).Rk);
                H((i-1)*nz+[1:nz],(i-1)*nz+[1:nz]) = H_i;
            
                f((i-1)*nz+[1:nxu]) = stage(i).fk;
            else
                H((i-1)*nz+[1:nxu],(i-1)*nz+[1:nxu]) = stage(i).Qk;
            
                f((i-1)*nz+[1:nxu]) = stage(i).fk;
            end
        end
        
        H = 0.5*(H+H');
        
        Aeq = zeros(nxu*(N+1),nz*N+nxu);
        beq = zeros(nxu*(N+1),1);
        
        x0scale = blkdiag(obj.Tx,obj.Tu)*[stage(1).x0;stage(1).u0];
        
        Aeq(1:nxu,1:nxu) = eye(nxu);
        beq(1:nxu) = x0scale;

        % z0 from current guess (xhor, uhor), with dU=0
        z0 = zeros(nz*N + nxu, 1);

        for i = 1:N
            % decision block i: [x; u] scaled, then dU
            xu_i = blkdiag(obj.Tx, obj.Tu) * [xhor(:,i); uhor(:,i)];  % 10x1
            z0((i-1)*nz + (1:nxu)) = xu_i;
            z0((i-1)*nz + nxu + (1:nu)) = 0; % dU
        end

        % terminal block (N+1): only [x; u] (scaled)
        xu_N1 = blkdiag(obj.Tx,obj.Tu) * [xhor(:,N+1); uhor(:,N)];  % usa ultimo u
        z0(N*nz + (1:nxu)) = xu_N1;

        
        
        for i = 1:N
        %     if i == 1
        %         Aeq((i-1)*nxu+[1:nxu],(i-1)*nz+[1:2*nz]) = [zeros(nxu,nxu),stage(i).Bk,-eye(nxu),zeros(nxu,nu)];
        %         beq((i-1)*nxu+[1:nxu]) = -stage(i).Ak*x0scale-stage(i).gk;
            if i<N
                Aeq((i)*nxu+[1:nxu],(i-1)*nz+[1:2*nz]) = [-stage(i).Ak,-stage(i).Bk,eye(nxu),zeros(nxu,nu)];
                beq((i)*nxu+[1:nxu]) = stage(i).gk;
            else
                Aeq((i)*nxu+[1:nxu],(i-1)*nz+[1:(nz+nxu)]) = [-stage(i).Ak,-stage(i).Bk,eye(nxu)];
                beq((i)*nxu+[1:nxu]) = stage(i).gk;
            end
        end
        
        % A = [];%ones(1,nz*N+nxu);
        % b = [];%zeros(ng*N,1);
        
        A = zeros(ng*N,nz*N+nxu);
        b = zeros(ng*N,1);
        
        for i = 1:N
            A((i-1)*ng+1,i*nz+[1:nxu]) = stage(i+1).Ck;
            b((i-1)*ng+1) = stage(i+1).ug;
            
            A((i-1)*ng+2,i*nz+[1:nxu]) = -stage(i+1).Ck;
            b((i-1)*ng+2) = -stage(i+1).lg;
        end
        
        LB = zeros(nz*N+nxu,1);
        UB = zeros(nz*N+nxu,1);
        
        for i=1:N+1
            if i<N+1
                LB((i-1)*nz+[1:nz]) = stage(i).lb;
                UB((i-1)*nz+[1:nz]) = stage(i).ub;
            else
                LB((i-1)*nz+[1:nxu]) = stage(i).lb(1:nxu);
                UB((i-1)*nz+[1:nxu]) = stage(i).ub(1:nxu);
            end
        end
        
        options = optimoptions(@quadprog,'Algorithm','interior-point-convex', ...
            'MaxIterations', 100, ...
            'Display','off');

        tic
        [z,~,exitflag,output,lambda] = quadprog(H,f,A,b,Aeq,beq,LB,UB,[],options);
        disp(output.message);
        exitflag
        QPtime = toc
        
        tolEq   = 1e-6;
        tolIneq = 1e-6;
        tolBnd  = 1e-8;
        
        needReport = (exitflag ~= 1);
        % =========================
        % Report SOLO se serve (nuovo)
        % =========================
        if needReport && obj.debug_mpc
            t_now = getCurrentTime(obj);
            obj.qpDebugReport( ...
                t_now, exitflag, output, QPtime, ...
                H,f,A,b,Aeq,beq,LB,UB, ...
                z, z0, stage, ...
                N, nz, nxu, nx, nu);
        end



        
        X = zeros(nx,N+1);
        U = zeros(nu,N);
        dU = zeros(nu,N);
        
        if exitflag == 1
            for i = 1:N+1
                X(1:nx,i) = obj.invTx*z((i-1)*nz+[1:nx]);
        
                if i>1
                    U(1:nu,i-1) = obj.invTu*z((i-1)*nz+nx+[1:nu]);
                end
        
                if i<=N
                    dU(1:nu,i) = z((i-1)*nz+nxu+[1:nu]);
                end    
            end

        end
        
        if exitflag ~= 1
             warning("QP non convergente: fallback");
             X = xhor; U = uhor; dU = zeros(nu,N);
        end
        
        info.exitflag = exitflag;
        
        end

        % ==========================================================
        % Helper locali (puoi metterli in fondo alla funzione)
        % ==========================================================
        function xu_scaled = get_xu_scaled_from_z(zvec, k, N, nz, nxu)
            % k = 1..N  usa blocco (k-1)
            % k = N+1   usa terminal block
            if k <= N
                base = (k-1)*nz;
                xu_scaled = zvec(base + (1:nxu));
            else
                base = N*nz;
                xu_scaled = zvec(base + (1:nxu));
            end
        end

        function du = get_du_from_z(zvec, k, N, nz, nxu, nu)
            % solo per k=1..N (nei primi N blocchi c'è dU)
            if k > N
                du = nan(nu,1);
                return;
            end
            base = (k-1)*nz;
            du = zvec(base + nxu + (1:nu));
        end

        function info = decode_z_index(j, N, nz, nx, nu, nxu)
            % Decodifica un indice globale j in (k, tipo variabile)
            info = struct('kind','', 'k',[], 'sub',[]);

            if j <= N*nz
                k   = floor((j-1)/nz) + 1;          % 1..N
                off = mod((j-1),nz) + 1;            % 1..nz

                if off <= nxu
                    if off <= nx
                        info.kind = 'x';   info.k = k; info.sub = off;         % x(off)
                    else
                        info.kind = 'u';   info.k = k; info.sub = off-nx;      % u(sub)
                    end
                else
                    info.kind = 'dU'; info.k = k; info.sub = off-nxu;          % dU(sub)
                end
            else
                % terminal block (k = N+1), solo xu
                off = j - N*nz;                       % 1..nxu
                k   = N+1;

                if off <= nx
                    info.kind = 'x'; info.k = k; info.sub = off;
                else
                    info.kind = 'u'; info.k = k; info.sub = off-nx;
                end
            end
        end

        %% Predizione GP lungo l'orizzonte usando traiettoria ottima precedente
        function [mu_d_seq, s2_d_seq] = localPredictGP_seq(obj, x_prev_seq, u_prev_seq, x_ref_seq, u_ref_seq)
            % Restituisce mu_d(k), s2_d(k) per k = 1..N
            % usa:
            %  - x_prev_seq: 6 x (N+1) (mux_h precedente)
            %  - u_prev_seq: N x 2      (u_trj_opt precedente)
            % se vuoti o mismatch, cade su reference (x_ref_seq,u_ref_seq)
            N = obj.Np;

            mu_d_seq = zeros(N,3);
            s2_d_seq = zeros(N,3);

            if isempty(obj.GP) || ~isfield(obj.GP, 'stats') || ...
                    ~isfield(obj.GP.stats, 'muZ') || ~isfield(obj.GP.stats, 'sZ') || ...
                    ~isfield(obj.GP.stats, 'muY') || ~isfield(obj.GP.stats, 'sY')
                return;
            end

            use_prev = ~isempty(x_prev_seq) && size(x_prev_seq,2) >= N+1 && ...
                ~isempty(u_prev_seq) && size(u_prev_seq,1) >= N;

            Z_phys = zeros(N,5);

            for k = 1:N
                if use_prev
                    % Stato per GP: usa la traiettoria ottima precedente, shiftata
                    idx_x = min(k+1, size(x_prev_seq,2));
                    xk_prev = x_prev_seq(:, idx_x);  % stato al passo k+1 precedente

                    vxk = xk_prev(4);
                    vyk = xk_prev(5);
                    omk = xk_prev(6);

                    % Input per GP:
                    % - primo step: usa feedforward (u_ref)
                    % - passi intermedi: usa u_prev_seq(k,:)
                    % - ultimo step: feedforward (u_ref)
                    if k == 1
                        uk = u_ref_seq(1,:).';
                    elseif k == N
                        uk = u_ref_seq(N,:).';
                    else
                        uk = u_prev_seq(k,:).';
                    end
                else
                    % fallback: usa reference pura
                    vxk = x_ref_seq(k,4);
                    vyk = x_ref_seq(k,5);
                    omk = x_ref_seq(k,6);
                    uk  = u_ref_seq(k,:).';
                end

                Fxk  = uk(1);
                delk = uk(2);

                Z_phys(k,:) = [vxk, vyk, omk, Fxk, delk];
            end

            % Normalizza come in training (z-score)
            muZ = obj.GP.stats.muZ(:).';   % 1x5
            sZ  = obj.GP.stats.sZ(:).';    % 1x5
            Zs  = (Z_phys - muZ) ./ sZ;    % Nx5

            % Predizione GP batch
            out = GRP.gp_predict_three(obj.GP, Zs);

            mu_d_seq = out.mu_not_norm;   % N x 3
            s2_d_seq = out.s2_not_norm;   % N x 3

            % Salva ultimo primo step per debug
            if N >= 1
                obj.mu_d_last = mu_d_seq(1,:).';
                obj.s2_d_last = s2_d_seq(1,:).';
            end
        end

        
        %% Reference leader lungo s (versione semplice a soglie di velocità)
        function s_ref_trj = localBuildLeaderRef(obj, s_now)
            Np    = obj.Np;
            dtMPC = obj.Ts_MPC;
        
            % Usa la stessa mappa v(s) a soglie
            v_now = obj.desiredSpeedFromS(s_now);   % restituisce uno scalare
            if obj.debug_mpc && obj.id == 1
                fprintf('s_now = %.1f, v_desired_now = %.2f\n', ...
                    s_now, v_now);
            end

            % Costruisco la traiettoria su s con velocità costante = v_now
            s_vec = s_now + (1:Np).' * (v_now * dtMPC);
        
            % Saturazione a fine reference
            s_max = obj.ref.s(end);
            s_vec(s_vec > s_max) = s_max;
        
            s_ref_trj = s_vec;
        end
        
        %% QoS (lasciato quasi invariato)
        function time_diff = QoS_evaluator(obj, Rx, link_name)
            valid_links = {'lead','pred','predpred'};
            assert(ismember(link_name, valid_links), ...
                'QoS_evaluator: invalid link_name "%s"', link_name);
            
            cam_valid_field = sprintf('cam_valid_%s', link_name);
            cam_field       = sprintf('cam_%s',       link_name);
            
            if isfield(Rx, cam_valid_field) && Rx.(cam_valid_field)
                time_diff = Rx.(cam_field).t_tx - obj.last_Rx.(cam_field).t_tx;
            else
                time_diff = getCurrentTime(obj) - obj.last_Rx.(cam_field).t_tx;
            end
            
            if time_diff <= 0.299 
                obj.QoS.(link_name) = 'operational';
            elseif time_diff >= 0.300  && time_diff <= 0.799
                obj.QoS.(link_name) = 'degraded';
            elseif time_diff >= 0.800
                obj.QoS.(link_name) = 'unsafe';
            end
        end
        
        %% Output Frenet [s, e_c] dallo stato
        function [s_i, e_c_i] = localOutputFromState(obj, x)
            X = x(1);
            Y = x(2);
            p = [X, Y];
            
            [s_star, e_c, ~] = world.project_point_on_reference( ...
                p, obj.ref.XY, obj.ref.s, false);
            
            s_i   = s_star;
            e_c_i = e_c;
        end
        
        %% Traiettoria s(t) da CAM
        function s_trj = localCompute_s_trj_from_cam(obj, cam_bus)
            XY = cam_bus.mu_path;
            Np = obj.Np;
            s_trj = zeros(Np,1);
            for t = 1:Np
                p = [XY(1,t), XY(2,t)];
                [s_star, ~, ~] = world.project_point_on_reference( ...
                    p, obj.ref.XY, obj.ref.s, false);
                s_trj(t) = s_star;
            end
        end
        
        %% Reference cooperativa da vicini
        function s_ref_i = localBuildNeighbourAverageRef(obj, Rx)
            Np      = obj.Np;
            s_ref_i = zeros(Np,1);
            
            if isempty(obj.nRow)
                s_ref_i = [];
                return;
            end
            
            neigh_s = {};
            neigh_j = [];
            
            if Rx.cam_valid_lead
                neigh_s{end+1} = obj.localCompute_s_trj_from_cam(Rx.cam_lead);
                neigh_j(end+1) = 1;
            end
            if Rx.cam_valid_pred
                neigh_s{end+1} = obj.localCompute_s_trj_from_cam(Rx.cam_pred);
                neigh_j(end+1) = max(obj.id-1,1);
            end
            if Rx.cam_valid_predpred
                neigh_s{end+1} = obj.localCompute_s_trj_from_cam(Rx.cam_predpred);
                neigh_j(end+1) = max(obj.id-2,1);
            end
            
            if isempty(neigh_s)
                s_ref_i = [];
                return;
            end
            
            for t = 1:Np
                s_sum = 0;
                w_sum = 0;
                for k = 1:numel(neigh_s)
                    j = neigh_j(k);
                    if j <= 0 || j > numel(obj.nRow), continue; end
                    
                    n_ij = obj.nRow(j);
                    if n_ij == 0, continue; end
                    
                    s_j_t = neigh_s{k}(t);
                    s_sum = s_sum + n_ij * (s_j_t + (j - obj.id)*obj.d0);
                    w_sum = w_sum + n_ij;
                end
                if w_sum > 0
                    s_ref_i(t) = s_sum / w_sum;
                else
                    s_ref_i(t) = obj.assumed_trj(t);
                end
            end
        end
        
        %% Aggiorna assumed_trj (shift dell'ultima soluzione)
        function updateAssumedTrajectory(obj)
            if isempty(obj.last_opt_s_trj) || numel(obj.last_opt_s_trj) ~= obj.Np
                return;
            end
            s_old = obj.last_opt_s_trj(:);
            s_new = zeros(obj.Np,1);
            s_new(1:obj.Np-1) = s_old(2:obj.Np);
            s_new(obj.Np)     = s_old(end);
            obj.assumed_trj   = s_new;
        end
        
     
        %% === GP: applica disturbo esterno al primo passo della predizione ===
        function localApplyGPdisturbance(obj, x0, Fx_nom, delta_nom)
            % Se GP non è disponibile o stats mancanti, non fare nulla
            if isempty(obj.GP) || ~isfield(obj.GP, 'stats') || ...
               ~isfield(obj.GP.stats, 'muZ') || ~isfield(obj.GP.stats, 'sZ') || ...
               ~isfield(obj.GP.stats, 'muY') || ~isfield(obj.GP.stats, 'sY')
                return;
            end
            
            % Stato attuale (fisico)
            vx0  = x0(4);
            vy0  = x0(5);
            om0  = x0(6);
            
            % Input nominale al primo passo
            Fx0  = Fx_nom;
            del0 = delta_nom;
            
            % Costruisci z_phys = [vx; vy; om; Fx; delta]
            z_phys = [vx0, vy0, om0, Fx0, del0];  % 1x5
            
            % Normalizza come in training (z-score)
            muZ = obj.GP.stats.muZ(:).';   % 1x5
            sZ  = obj.GP.stats.sZ(:).';    % 1x5
            Zs  = (z_phys - muZ) ./ sZ;    % 1x5 in scala z-score
            
            % Predizione GP (usa la tua funzione esistente)
            % out.mu_not_norm : Nx3 (accelerazioni residue fisiche)
            % out.s2_not_norm : Nx3 (varianze fisiche)
            out = GRP.gp_predict_three(obj.GP, Zs);
            
            mu_d0 = out.mu_not_norm(1,:).';   % 3x1  [ax_res; ay_res; omegaDot_res]
            s2_d0 = out.s2_not_norm(1,:).';   % 3x1
            
            obj.mu_d_last = mu_d0;  
            obj.s2_d_last = s2_d0;
            
            % Applica disturbo solo al primo passo di predizione:
            % x1_corr = x1_nom + Bd * mu_d0
            if isempty(obj.Bd)
                obj.Bd = [zeros(3,3); eye(3)];
            end
            if size(obj.mux_h,2) >= 2
                x1_nom  = obj.mux_h(:,2);
                x1_corr = x1_nom + obj.Bd * mu_d0;
                obj.mux_h(:,2) = x1_corr;
            end
        end

        function qpDebugReport(obj, t_now, exitflag, output, QPtime, ...
                       H,f,A,b,Aeq,beq,LB,UB, z, z0, stage, ...
                       N, nz, nxu, nx, nu)

    fprintf('\n====================================================\n');
    fprintf('QP DEBUG REPORT | veh-%d | t=%.6f\n', obj.id, t_now);
    fprintf('exitflag=%d | QPtime=%.4f s\n', exitflag, QPtime);
    if isfield(output,'message')
        fprintf('quadprog: %s\n', output.message);
    end

    % ---------- 0) sanity ----------
    if any(~isfinite([f; beq; LB; UB]))
        fprintf('!!! Found NaN/Inf in vectors (f/beq/LB/UB)\n');
    end
    if any(~isfinite(H(:))) || any(~isfinite(Aeq(:))) || any(~isfinite(A(:)))
        fprintf('!!! Found NaN/Inf in matrices (H/Aeq/A)\n');
    end

    % ---------- 1) bounds consistency ----------
    bad = find(LB > UB);
    if ~isempty(bad)
        fprintf('!!! Found LB>UB for %d vars. First examples:\n', numel(bad));
        for kk = 1:min(5,numel(bad))
            j = bad(kk);
            info = obj.qpDecodeIndex(j,N,nz,nxu,nx,nu);
            [lb_phys, ub_phys] = obj.qpBoundsPhys(info, LB(j), UB(j));
            fprintf('  j=%d  %s  LB=%.6g UB=%.6g  | phys=[%.6g, %.6g]\n', ...
                j, info.name, LB(j), UB(j), lb_phys, ub_phys);
        end
        fprintf('>>> QUESTO da solo rende il QP infeasible.\n');
    end

    % scegli vettore per diagnosticare residui (se z vuoto -> usa z0)
    z_dbg = z;
    if isempty(z_dbg)
        z_dbg = z0;
        fprintf('NOTE: z is empty -> diagnostics computed on z0 (initial guess)\n');
    end

    % ---------- 2) check "INITIAL CONDITION vs bounds" (causa #1 più frequente) ----------
    % Aeq(1:nxu,1:nxu)=I e beq(1:nxu)=x0scale
    req0 = beq(1:nxu);
    violLB0 = LB(1:nxu) - req0;   % >0 = viola LB
    violUB0 = req0 - UB(1:nxu);   % >0 = viola UB

    [mLB0, iLB0] = max(violLB0);
    [mUB0, iUB0] = max(violUB0);

    if mLB0 > 0 || mUB0 > 0
        fprintf('\n>>> INITIAL CONDITION INFEASIBLE w.r.t. bounds:\n');
        if mLB0 >= mUB0
            j = iLB0; which = 'LB'; viol = mLB0;
        else
            j = iUB0; which = 'UB'; viol = mUB0;
        end
        info = obj.qpDecodeIndex(j,N,nz,nxu,nx,nu);

        [req_phys, lb_phys, ub_phys] = obj.qpReqAndBoundsPhys(info, req0(j), LB(j), UB(j));

        fprintf('  worst: %s violated by %.3e (scaled)\n', which, viol);
        fprintf('  var: %s\n', info.name);
        fprintf('  required (beq) = %.6g | bounds=[%.6g, %.6g]\n', req0(j), LB(j), UB(j));
        fprintf('  required_phys  = %.6g | bounds_phys=[%.6g, %.6g]\n', req_phys, lb_phys, ub_phys);

        fprintf('  >>> Se qui esce psi: il tuo bound su yaw assoluto è troppo stretto.\n');
    else
        fprintf('\nINITIAL CONDITION within bounds: OK\n');
    end

    % ---------- 3) warm-start bound violation (spiega "UB at global idx=...") ----------
    violLB = LB - z0;
    violUB = z0 - UB;
    [mLB, iLB] = max(violLB);
    [mUB, iUB] = max(violUB);
    if mLB > 0 || mUB > 0
        fprintf('\nWarm-start z0 violates bounds:\n');
        if mLB >= mUB
            j=iLB; which='LB'; viol=mLB;
        else
            j=iUB; which='UB'; viol=mUB;
        end
        info = obj.qpDecodeIndex(j,N,nz,nxu,nx,nu);
        [z0_phys, lb_phys, ub_phys] = obj.qpReqAndBoundsPhys(info, z0(j), LB(j), UB(j));

        fprintf('  worst: %s at j=%d by %.3e (scaled)\n', which, j, viol);
        fprintf('  var: %s\n', info.name);
        fprintf('  z0=%.6g | bounds=[%.6g, %.6g]\n', z0(j), LB(j), UB(j));
        fprintf('  z0_phys=%.6g | bounds_phys=[%.6g, %.6g]\n', z0_phys, lb_phys, ub_phys);
    end

    % ---------- 4) equality residuals ----------
    if ~isempty(Aeq)
        r_eq = Aeq*z_dbg - beq;
        [eq_max, eq_row] = max(abs(r_eq));
        fprintf('\nmax|Aeq*z - beq| = %.3e at row %d\n', eq_max, eq_row);

        blk = floor((eq_row-1)/nxu) + 1;       % 1..N+1
        row_in_blk = mod(eq_row-1,nxu) + 1;
        if blk == 1
            fprintf('  -> block: INITIAL CONDITION | row-in-block=%d\n', row_in_blk);
            % qui è 1-sparse: è letteralmente z(j)=beq(j)
            j = row_in_blk;
            info = obj.qpDecodeIndex(j,N,nz,nxu,nx,nu);
            [req_phys, lb_phys, ub_phys] = obj.qpReqAndBoundsPhys(info, beq(j), LB(j), UB(j));
            fprintf('  -> var: %s | required=%.6g (phys=%.6g) | bounds_phys=[%.6g, %.6g]\n', ...
                info.name, beq(j), req_phys, lb_phys, ub_phys);
        else
            fprintf('  -> block: DYNAMICS i=%d | row-in-block=%d\n', blk-1, row_in_blk);
            % stampa le variabili più pesanti di quella riga
            rowv = Aeq(eq_row,:);
            cols = find(abs(rowv) > 1e-10);
            [~,ord] = sort(abs(rowv(cols)),'descend');
            cols = cols(ord);
            m = min(6,numel(cols));
            fprintf('  Top vars in this equality row:\n');
            for ii=1:m
                j = cols(ii);
                info = obj.qpDecodeIndex(j,N,nz,nxu,nx,nu);
                fprintf('    %s : coeff=%.3g, z_dbg=%.3g, LB=%.3g, UB=%.3g\n', ...
                    info.name, rowv(j), z_dbg(j), LB(j), UB(j));
            end
        end
    end

    % ---------- 5) inequality residuals (track) ----------
    if ~isempty(A)
        r_in = A*z_dbg - b;    % must be <= 0
        [ineq_max, ineq_row] = max(r_in);
        fprintf('\nmax(A*z - b) = %.3e at row %d\n', ineq_max, ineq_row);

        if ineq_max > 1e-6
            ng = 2;
            step_i = floor((ineq_row-1)/ng) + 1;     % 1..N
            ttype  = mod((ineq_row-1),ng) + 1;       % 1=upper,2=lower
            k = step_i + 1;                          % perché A usa stage(k)=stage(i+1)
            fprintf('  -> worst track constraint at horizon step=%d (k=%d), type=%d (1=upper,2=lower)\n', ...
                step_i, k, ttype);

            xu_scaled = obj.qpExtractXu(z_dbg, k, N, nz, nxu);
            x_scaled  = xu_scaled(1:nx);
            u_scaled  = xu_scaled(nx+1:nxu);

            x_phys = obj.invTx * x_scaled;
            u_phys = obj.invTu * u_scaled;

            fprintf('  x_phys(k=%d)=[x=%.3f y=%.3f psi=%.3f vx=%.3f vy=%.3f om=%.3f s=%.3f]\n', ...
                k, x_phys(1),x_phys(2),x_phys(3),x_phys(4),x_phys(5),x_phys(6),x_phys(7));
            fprintf('  u_phys(k=%d)=[D=%.4f delta=%.4f vtheta=%.4f]\n', ...
                k, u_phys(1), u_phys(2), u_phys(3));

            lhs = stage(k).Ck * xu_scaled;
            fprintf('  lhs = %.6g | bounds: lg=%.6g, ug=%.6g\n', lhs, stage(k).lg, stage(k).ug);

            if ttype==1
                fprintf('  violation = lhs - ug = %.3e\n', lhs - stage(k).ug);
            else
                fprintf('  violation = lg - lhs = %.3e\n', stage(k).lg - lhs);
            end
        end
    end

    % ---------- 6) salva snapshot (post-mortem) ----------
    try
        dumpdir = fullfile(tempdir,'GRP_DMPC_QP_FAILS');
        if ~exist(dumpdir,'dir'); mkdir(dumpdir); end
        fn = fullfile(dumpdir, sprintf('veh%d_t%.6f_exit%d.mat', obj.id, t_now, exitflag));
        save(fn,'H','f','A','b','Aeq','beq','LB','UB','z','z0','stage','exitflag','output','QPtime');
        fprintf('\nSaved snapshot: %s\n', fn);
    catch ME
        fprintf('\nCould not save snapshot: %s\n', ME.message);
    end

    fprintf('====================================================\n\n');
end

function xu_scaled = qpExtractXu(obj, zvec, k, N, nz, nxu)
    %#ok<INUSD>
    if k <= N
        base = (k-1)*nz;
        xu_scaled = zvec(base + (1:nxu));
    else
        base = N*nz;
        xu_scaled = zvec(base + (1:nxu));
    end
end

function info = qpDecodeIndex(obj, j, N, nz, nxu, nx, nu)
    %#ok<INUSD>
    info = struct('kind','', 'k',[], 'sub',[], 'name','');

    stateNames = {'x','y','psi','vx','vy','omega','s'};
    inputNames = {'D','delta','vtheta'};
    duNames    = {'dD','ddelta','dvtheta'};

    if j <= N*nz
        k   = floor((j-1)/nz) + 1;      % 1..N
        off = mod((j-1),nz) + 1;        % 1..nz

        if off <= nxu
            if off <= nx
                info.kind='x'; info.k=k; info.sub=off;
                info.name = sprintf('x[%d].%s', k, stateNames{off});
            else
                s = off-nx;
                info.kind='u'; info.k=k; info.sub=s;
                info.name = sprintf('u[%d].%s', k, inputNames{s});
            end
        else
            s = off-nxu;
            info.kind='dU'; info.k=k; info.sub=s;
            info.name = sprintf('dU[%d].%s', k, duNames{s});
        end
    else
        % terminal block (k=N+1), only xu
        off = j - N*nz;                 % 1..nxu
        k   = N+1;

        if off <= nx
            info.kind='x'; info.k=k; info.sub=off;
            info.name = sprintf('x[%d].%s', k, stateNames{off});
        else
            s = off-nx;
            info.kind='u'; info.k=k; info.sub=s;
            info.name = sprintf('u[%d].%s(term)', k, inputNames{s});
        end
    end
end

function [val_phys, lb_phys, ub_phys] = qpReqAndBoundsPhys(obj, info, val_scaled, lb_scaled, ub_scaled)
    val_phys = obj.qpToPhys(info, val_scaled);
    lb_phys  = obj.qpToPhys(info, lb_scaled);
    ub_phys  = obj.qpToPhys(info, ub_scaled);
end

function [lb_phys, ub_phys] = qpBoundsPhys(obj, info, lb_scaled, ub_scaled)
    lb_phys = obj.qpToPhys(info, lb_scaled);
    ub_phys = obj.qpToPhys(info, ub_scaled);
end

function val_phys = qpToPhys(obj, info, val_scaled)
    switch info.kind
        case 'x'
            val_phys = obj.invTx(info.sub, info.sub) * val_scaled;
        case 'u'
            val_phys = obj.invTu(info.sub, info.sub) * val_scaled;
        case 'dU'
            % assumo dU scalato come u (coerente con TDu=Tu nel tuo set)
            val_phys = obj.invTu(info.sub, info.sub) * val_scaled;
        otherwise
            val_phys = val_scaled;
    end
end

    end
end
