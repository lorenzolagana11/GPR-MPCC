function make_vehicle_ref_model()
    modelRef = 'vehicle_ref';

    % Se esiste, lo cancello
    if bdIsLoaded(modelRef)
        close_system(modelRef,0);
    end
    if exist([modelRef '.slx'],'file')
        delete([modelRef '.slx']);
    end

    % Crea nuovo modello vuoto
    new_system(modelRef);
    open_system(modelRef);
    set_param(modelRef,'SignalLogging','on');

    %==================================================================
    % PORTE TOP-LEVEL (uguali a quelle del Subsystem Vehicle_i)
    %==================================================================

    % In 1: Rx (Bus: Bus_OMNeT_Veh)
    add_block('simulink/Ports & Subsystems/In1', [modelRef '/Rx'], ...
              'Position',[30 80 60 100]);
    set_param([modelRef '/Rx'], 'OutDataTypeStr','Bus: Bus_OMNeT_Veh');

    % Out 1: Tx (Bus: Bus_V2X_TX)
    add_block('simulink/Ports & Subsystems/Out1', [modelRef '/Tx'], ...
              'Position',[850 80 880 100]);
    set_param([modelRef '/Tx'], 'OutDataTypeStr','Bus: Bus_V2X_TX');
    set_param([modelRef '/Tx'], 'Port','1');

    % Out 2: Y (visualization [X;Y;yaw])
    add_block('simulink/Ports & Subsystems/Out1', [modelRef '/Y'], ...
              'Position',[850 160 880 180]);
    set_param([modelRef '/Y'], 'Port','2');

    % === Nuovi OUTPORT per logging per-veicolo ===
    % Out 3: delta_cmd (uscita sterzo MPC)
    add_block('simulink/Ports & Subsystems/Out1', [modelRef '/delta_cmd'], ...
              'Position',[850 220 880 240]);
    set_param([modelRef '/delta_cmd'], 'Port','3');

    % Out 4: Next_Veh_Mean_State (stato prossimo previsto)
    add_block('simulink/Ports & Subsystems/Out1', [modelRef '/Next_Veh_Mean_State'], ...
              'Position',[850 260 880 280]);
    set_param([modelRef '/Next_Veh_Mean_State'], 'Port','4');
    set_param([modelRef '/Next_Veh_Mean_State'], 'OutDataTypeStr', 'Bus: Bus_VehState');

    % Out 5: S_x_h (varianze stato lungo orizzonte)
    add_block('simulink/Ports & Subsystems/Out1', [modelRef '/S_x_h'], ...
              'Position',[850 300 880 320]);
    set_param([modelRef '/S_x_h'], 'Port','5');

    % Out 6: Mu_x_h (mean state lungo orizzonte)
    add_block('simulink/Ports & Subsystems/Out1', [modelRef '/Mu_x_h'], ...
              'Position',[850 340 880 360]);
    set_param([modelRef '/Mu_x_h'], 'Port','6');

    % Out 7: next_state_nominal
    add_block('simulink/Ports & Subsystems/Out1', [modelRef '/next_state_nominal'], ...
              'Position',[850 380 880 400]);
    set_param([modelRef '/next_state_nominal'], 'Port','7');

    %==================================================================
    %  BLOCCO GRP_DMPC (stessa interfaccia di Vehicle_i)
    %==================================================================
    mpcBlk = [modelRef '/GRP_DMPC'];
    add_block('built-in/MATLABSystem', mpcBlk, ...
              'Position',[50 200 200 350]);
    set_param(mpcBlk, 'System','alg.GRP_DMPC', ...
                      'SimulateUsing','Interpreted execution');

    % Parametri espressi in termini di Model Arguments
    set_param(mpcBlk, 'id'        , 'veh_id');
    set_param(mpcBlk, 'X_o'       , 'X0');
    set_param(mpcBlk, 'xdot_o'    , 'xdot0');
    set_param(mpcBlk, 'Y_o'       , 'Y0');
    set_param(mpcBlk, 'ydot_o'    , 'ydot0');
    set_param(mpcBlk, 'yaw_o'     , 'Yaw0');
    set_param(mpcBlk, 'yaw_rate_o', 'yawrate0');

    %==================================================================
    %  Vehicle Dynamics Blockset: Vehicle Body 3DOF (Dual Track + Fx_des)
    %==================================================================
    vbName = [modelRef '/VehicleBody3DOF'];
    % stesso blocco usato in make_top_model
    add_block('autolibshared/Vehicle Body 3DOF Single Track', vbName, ...
              'Position',[350 60 520 250]);

    % Parametri del veicolo come arguments, in modalità Dual Track
    plant_mass=1300;
    set_param(vbName, ...
        'trackMode', 'Dual', ...                            % come in make_top_model
        'inputMode','External longitudinal forces', ...     % FwF, FwR esterne
        'Fznom', num2str(plant_mass * 9.81 / 4), ...         % carico nominale per ruota
        'h',      '0', ...                                 % altezza Cg
        'm',      'veh_mass', ...
        'a',      'a_front', ...
        'b',      'b_rear',  ...
        'X_o',    'X0', ...
        'xdot_o', 'xdot0', ...
        'Y_o',    'Y0', ...
        'ydot_o', 'ydot0', ...
        'Izz',    'Izz_val', ...
        'psi_o',  'Yaw0', ...
        'r_o',    'yawrate0', ...
        'sigma_f','1', ...      % front tire relaxation length
        'sigma_r','1');         % rear tire relaxation length

    % === LOGGING prima uscita del blocco VehicleBody3DOF ===
    hVeh = get_param(vbName, 'Handle');
    pVeh = get_param(hVeh, 'PortHandles');
    % Abilita Signal Logging sulla prima uscita (bus info)
    set_param(pVeh.Outport(1), 'DataLogging', 'on', ...
        'DataLoggingNameMode', 'Custom', ...
        'DataLoggingName', 'VehBody_Info');

    %==================================================================
    % Bus Selector Info -> stato 6x1 per il DMPC
    %==================================================================
    infoSelBlk = [modelRef '/InfoBusSel'];
    add_block('simulink/Signal Routing/Bus Selector', infoSelBlk, ...
              'Position',[550 60 560 200]);
    set_param(infoSelBlk, 'OutputSignals', ...
        ['InertFrm.Cg.Disp.X,' ...
         'InertFrm.Cg.Disp.Y,' ...
         'InertFrm.Cg.Ang.psi,' ...
         'BdyFrm.Cg.Vel.xdot,' ...
         'BdyFrm.Cg.Vel.ydot,' ...
         'BdyFrm.Cg.AngVel.r']);

    % Mux per costruire lo stato 6x1
    vehStateMux = [modelRef '/VehState_mux'];
    add_block('simulink/Signal Routing/Mux', vehStateMux, ...
              'Inputs','6', 'Position',[650 60 660 200]);

    %==================================================================
    % Modello nominale (nom_dyn) – stesso schema di make_top_model
    %==================================================================
    nomBlk = [modelRef '/nom_dyn'];
    add_block('built-in/MATLABSystem', nomBlk, ...
              'Position',[650 220 800 320]);
    set_param(nomBlk, 'System','alg.NominalModelFxFrontOnly_ExternalState', ...
                       'SimulateUsing','Interpreted execution');

    %==================================================================
    % Mux per visualizzazione Y = [X;Y;yaw]
    %==================================================================
    vizMux = [modelRef '/viz_mux'];
    add_block('simulink/Signal Routing/Mux', vizMux, ...
              'Inputs','3', 'Position',[700 120 710 150]);

    %==================================================================
    % COLLEGAMENTI INTERNI (allineati a Vehicle_i in make_top_model)
    %==================================================================

    % VehicleBody3DOF Info (Outport #1) -> InfoBusSel
    add_line(modelRef, 'VehicleBody3DOF/1', 'InfoBusSel/1', 'autorouting','on');

    % InfoBusSel -> Mux stato
    hInfo = get_param(infoSelBlk, 'Handle');
    hMux  = get_param(vehStateMux, 'Handle');
    pInfo = get_param(hInfo, 'PortHandles');
    pMux  = get_param(hMux, 'PortHandles');
    for k = 1:6
        add_line(modelRef, pInfo.Outport(k), pMux.Inport(k),'autorouting','on');
    end

    % Mux stato -> ingresso stato del GRP_DMPC (Inport #1)
    hDMPC = get_param(mpcBlk, 'Handle');
    pDMPC = get_param(hDMPC, 'PortHandles');
    add_line(modelRef, pMux.Outport(1), pDMPC.Inport(1), 'autorouting','on');

    % Rx (In1) -> GRP_DMPC/2 (Bus Rx)
    add_line(modelRef, 'Rx/1', 'GRP_DMPC/2', 'autorouting','on');

    %==================================================================
    % Collegamenti GRP_DMPC -> VehicleBody3DOF (Dual Track)
    %  - GRP_DMPC/5 : delta_cmd
    %  - GRP_DMPC/2 : Fx_des
    %==================================================================

    % --- delta_cmd -> [delta; delta] -> WhlAngF (input #1) ---
    deltaVecBlk = [modelRef '/DeltaVec'];
    add_block('simulink/Math Operations/Vector Concatenate', deltaVecBlk, ...
        'NumInputs','2', ...
        'Position',[150 0 180 30]);

    add_line(modelRef, 'GRP_DMPC/5', 'DeltaVec/1', 'autorouting','on');
    add_line(modelRef, 'GRP_DMPC/5', 'DeltaVec/2', 'autorouting','on');
    add_line(modelRef, 'DeltaVec/1', 'VehicleBody3DOF/1', 'autorouting','on');

    % --- Fx_des -> 0.5*Fx_des -> [Fx/2; Fx/2] -> FwF (input #2) ---
    fxGainBlk = [modelRef '/Fx_half'];
    add_block('simulink/Math Operations/Gain', fxGainBlk, ...
        'Gain','0.5', ...
        'Position',[100 50 130 80]);

    fxVecBlk = [modelRef '/FxFrontVec'];
    add_block('simulink/Math Operations/Vector Concatenate', fxVecBlk, ...
        'NumInputs','2', ...
        'Position',[150 50 180 80]);

    add_line(modelRef, 'GRP_DMPC/2', 'Fx_half/1', 'autorouting','on');
    add_line(modelRef, 'Fx_half/1', 'FxFrontVec/1', 'autorouting','on');
    add_line(modelRef, 'Fx_half/1', 'FxFrontVec/2', 'autorouting','on');
    add_line(modelRef, 'FxFrontVec/1', 'VehicleBody3DOF/3', 'autorouting','on');

    % --- FwR = [0; 0] -> input #3 ---
    fwRconstBlk = [modelRef '/FwR_const'];
    add_block('simulink/Sources/Constant', fwRconstBlk, ...
        'Value','0', ...
        'Position',[80 100 110 130]);

    fwRvecBlk = [modelRef '/FwR_vec'];
    add_block('simulink/Math Operations/Vector Concatenate', fwRvecBlk, ...
        'NumInputs','2', ...
        'Position',[150 100 180 130]);

    add_line(modelRef, 'FwR_const/1', 'FwR_vec/1', 'autorouting','on');
    add_line(modelRef, 'FwR_const/1', 'FwR_vec/2', 'autorouting','on');
    add_line(modelRef, 'FwR_vec/1', 'VehicleBody3DOF/2', 'autorouting','on');

    %==================================================================
    % Stato per nom_dyn + ingressi Fx_des, delta (stessa logica di make_top_model)
    %==================================================================
    add_line(modelRef,'InfoBusSel/1','nom_dyn/1','autorouting','on');
    add_line(modelRef,'InfoBusSel/2','nom_dyn/2','autorouting','on');
    add_line(modelRef,'InfoBusSel/3','nom_dyn/3','autorouting','on');
    add_line(modelRef,'InfoBusSel/4','nom_dyn/4','autorouting','on');
    add_line(modelRef,'InfoBusSel/5','nom_dyn/5','autorouting','on');
    add_line(modelRef,'InfoBusSel/6','nom_dyn/6','autorouting','on');
    add_line(modelRef,'GRP_DMPC/2','nom_dyn/7','autorouting','on'); % Fx_des
    add_line(modelRef,'GRP_DMPC/5','nom_dyn/8','autorouting','on'); % delta
    add_line(modelRef,'nom_dyn/1','next_state_nominal/1','autorouting','on');

    % === Collegamenti dai segnali DMPC ai nuovi Outport ===
    add_line(modelRef,'GRP_DMPC/5','delta_cmd/1','autorouting','on');
    add_line(modelRef,'GRP_DMPC/6','Next_Veh_Mean_State/1','autorouting','on');
    add_line(modelRef,'GRP_DMPC/7','S_x_h/1','autorouting','on');
    add_line(modelRef,'GRP_DMPC/8','Mu_x_h/1','autorouting','on');
    % Tx (Outport #1 del controller) -> Outport top-level Tx
    add_line(modelRef,'GRP_DMPC/1','Tx/1','autorouting','on');

    %==================================================================
    % Y per viz: X,Y,yaw dal BusSel -> viz_mux -> Y
    %==================================================================
    add_line(modelRef, 'InfoBusSel/1','viz_mux/1','autorouting','on');
    add_line(modelRef, 'InfoBusSel/2','viz_mux/2','autorouting','on');
    add_line(modelRef, 'InfoBusSel/3','viz_mux/3','autorouting','on');
    add_line(modelRef, 'viz_mux/1','Y/1','autorouting','on');

    %==================================================================
    % Model Workspace: default arguments (allineati al plant di make_top_model)
    %==================================================================
    ws = get_param(modelRef, 'ModelWorkspace');

    assignin(ws, 'veh_id',    1);
    assignin(ws, 'X0',        0);
    assignin(ws, 'Y0',        0);
    assignin(ws, 'xdot0',     1);
    assignin(ws, 'ydot0',     0);
    assignin(ws, 'Yaw0',      0);
    assignin(ws, 'yawrate0',  0);
    assignin(ws, 'veh_mass',  1300);
    assignin(ws, 'a_front',   1.0);  
    assignin(ws, 'b_rear',    1.8);   
    assignin(ws, 'Izz_val',   2300);
    assignin(ws, 'Fznom',   plant_mass * 9.81 / 4);

    set_param(modelRef, 'ParameterArgumentNames', ...
        'veh_id,X0,Y0,xdot0,ydot0,Yaw0,yawrate0,veh_mass,a_front,b_rear,Izz_val,Fznom');

    % === Solver del modello referenziato: deve essere fixed-step ===
    set_param(modelRef, ...
        'SolverType','Fixed-step', ...
        'Solver',    'ode4', ...
        'FixedStep', 'auto', ...
        'EnableMultiTasking',           'on',          ...     % Treat each discrete rate as a separate task
        'AutoInsertRateTranBlk',        'on',          ...     % Automatically handle rate transition...
        'AllowMultiTaskInputOutput',    'on');                 % Allow multiple tasks to access I/O);

    % Aggiorna per far propagare tipi e dimensioni
    set_param(modelRef,'SimulationCommand','update');

    save_system(modelRef);
    disp('[OK] vehicle_ref.slx creato (Dual Track + Fx_des, allineato a make_top_model).');

end
