%Sono rimasto cosi, notte 19/10->5:19
%Ho settato tutti i collegamenti base. attualmente la logica è smeplice, la
%rete invia solo ogni 100ms i dati registrati dai veicoli un millisecondo
%prima. Questa cosa del millisecondo è perfetta, devi solamente
%implementare il fatto che si possano perdere o meno.
% In questo momento hai solo un Ts di ritardo nella trasmissione,
% tarscurabile o no, vedi tu.

%In ogni caso se mantieni cosi, sulla trasmissione hai sempre Ts di
%ritardo.

%insieme ai problemi di comunicazione di rete devi definire il meccanismo
%di QoS e anche le GDU IN QUESTO CODICE, poi in base al controllore tuna i
%safety contracts 



%I veicoli inviano i pacchetti sempre a ogni Ts. Ma la rete OMneT
%!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
% risponde solo ogni 100ms, 

classdef ControllerSys < matlab.System      
    % È un matlab.System usato in un MATLAB System block di Simulink.
    % ControllerSys: controllore che riceve un BUS V2X in ingresso (RX)
    % e restituisce un BUS V2X in uscita (TX), oltre al comando u.
    %
    % Ingressi:
    %   Rx (Bus: Bus_OMNeT_Veh)  -> struct con campi cam, denm, qos
    %   y  (double [2x1])     -> [x_i; v_i] misura locale (con eventuale delay a monte)
    % Uscite:
    %   u  (double [1x1])     -> accelerazione [m/s^2]
    %   Tx (Bus: Bus_V2X_TX)  -> struct con sottobus cam, denm

    % =================== Parametri ===================
    properties(Nontunable)
        Ts_crtl = 0.05;
        Ts=0.01;
        Ts_cam = 0.1;
        Kp = 0.2;
        Kd = 0.6;
        d_ref = 10;    % distanza desiderata dal predecessore [m]
        id   = 0;      % sovrascritto dal make_top_model
        v_ref = 5;     % velocità target (fallback leader) [m/s]

        thr_oper_ms = 400;  % <400ms => Operative
        thr_degr_ms = 800;  % <800ms => Degraded, altrimenti Unsafe

        debug_comm=true;
        debug_QoS=true;

    end

    % =================== Stato interno ===================
    properties(Access=private)
        RxTemplate   % struct tipato per Bus_V2X_TX
        TxTemplate   % struct tipato per Bus_V2X_TX
        CamTemplate  % struct tipato per Bus_CAM
        DenmTemplate % struct tipato per Bus_DENM
        first_access
        last_Rx
        QoS = struct( 'lead',    "operational", ...
            'pred',      "operational", ...
            'predpred',  "operational" );
    end

    % =================== Metodi ===================
    methods(Access=protected)

        function setupImpl(obj)
            % Imposta parametri dal base workspace (opzionale)
            if evalin('base','exist(''P'',''var'')')
                P = evalin('base','P');
                if isfield(P,'Ts_ctrl'), obj.Ts_crtl = P.Ts_ctrl; end
                if isfield(P,'Ts'), obj.Ts = P.Ts; end
                if isfield(P,'Vref'),    obj.v_ref  = P.Vref;    end
                if isfield(P,'id'),      obj.id     = P.id;      end
                if isfield(P,'Ts_cam'),      obj.Ts_cam     = P.Ts_cam;      end
            end

            % Verifica che gli oggetti bus esistano e crea template tipati
            assert(evalin('base','exist(''Bus_V2X_TX'',''var'')==1'), ...
                'Bus_V2X_TX non trovato nel base workspace. Esegui build_buses_busified.');
            assert(evalin('base','exist(''Bus_CAM'',''var'')==1'),    ...
                'Bus_CAM non trovato nel base workspace. Esegui build_buses_busified.');
            assert(evalin('base','exist(''Bus_DENM'',''var'')==1'),   ...
                'Bus_DENM non trovato nel base workspace. Esegui build_buses_busified.');

            obj.last_Rx      = Simulink.Bus.createMATLABStruct('Bus_OMNeT_Veh');
            % I veicoli che nonhanno predpred (solo il 2°) avra il flag
            % last_Rx.cam_valid_predpred=0 e nellla print di QoS dà il
            % tempo corrente di simulazione perche calcola la differenz con
            % il template che è a 0.

            obj.RxTemplate   = Simulink.Bus.createMATLABStruct('Bus_OMNeT_Veh');
            obj.TxTemplate   = Simulink.Bus.createMATLABStruct('Bus_V2X_TX');
            obj.CamTemplate  = Simulink.Bus.createMATLABStruct('Bus_CAM');
            obj.DenmTemplate = Simulink.Bus.createMATLABStruct('Bus_DENM');
            obj.first_access=true;
        end

        function [u, Tx] = stepImpl(obj, Rx, y) 
        % gestione ogni Ts

            % When we link togheter block in simulink trhoungt input port,
            % then the stepImpl matlab function expect the input port data
            % as input. The order of the data is the real order deifned in
            % simulink
                % stepImpl(obj, Rx, y), It takes in input the bus RX and y

            % --- Misure locali --- taken directly from the input port of the block 
            x = y(1);   % position vehicle i
            y_cartes = y(2);
            v = y(3);   % velocity vehicle i


            %if obj.first_access==true             end


            % --- Letture dal BUS RX ---
            % Nota: Rx è un struct tipato, con sottostruct: 
            % BUS_CAM  : cam_lead,cam_pred,cam_predpred 
            % booleans : cam_valid_lead,cam_valid_pred,cam_valid_predpred,denm_valid
            % BUS_DENM : rx_denm_veh1, rx_denm_veh2, rx_denm_veh3, rx_denm_veh4

            %----------------Start DEBUG------------------
         if obj.debug_comm
            fprintf('controller vehicle-%d\n', obj.id);
            fprintf('Controller->simulation time: %d\n',getCurrentTime(obj))
            fprintf('dati ricevuti dal controller:-->Rx\n\n')
            disp(Rx) 
            % Qui invece ho a disposizione i dati che sono stati generati
            % all'istante precedente. Se il tempo di simulazione è 9.42
            % ricevo i dati generati a 9.41

            
            if Rx.denm_valid 
                %esegui operazioni per il Denm
                disp('DENM arrivato, ancora non configurati')
            end
            if Rx.cam_valid_lead 
                %esegui operazioni per ricezione del CAM
                disp('Dati ricevuti del leader:')
                disp(Rx.cam_lead)
            else
                disp('Nessun dato ricevuto dal leader')
            end
            if Rx.cam_valid_pred 
                %esegui operazioni per ricezione del CAM
                disp('Dati ricevuti dal pred:')
                disp(Rx.cam_pred)
            else
                disp('Nessun dato ricevuto dal pred')
            end
            if Rx.cam_valid_predpred 
                %esegui operazioni per ricezione del CAM
                disp('Dati ricevuti dal predpred:')
                disp(Rx.cam_predpred)
            else
                disp('Nessun dato ricevuto dal predpred')    
            end


            if obj.id>1  % per il leader stampa l'oggetto inizializzato 
            fprintf('Vehicle %d, Last RX:',obj.id)
            disp(obj.last_Rx)
            %disp(obj.last_Rx.cam_lead)
            %disp(obj.last_Rx.cam_pred)
            %disp(obj.last_Rx.cam_predpred)
            end

        end
            
            %le letture delle info utili al controllo vanno prese da qua
            
            %Calcolo QoS
            if obj.id==1
                %sono nel leader
                % impostare il comando esterno per il leader
                % e la sua ref_trj

                %riceve solo i DENM da altri veicoli. Caso rarissimo, solo
                %per guasti, potrei praticamente non fargli fare nulla
                %Puo anche ricevere DENM dai veicoli che erano collegati 
                %a quel veicolo per questioni di riottimizzazione del
                %traffico.


% questa cosa della traiettoria è molto particolare, non so che devo inviare
% ai follower, se solo qualche sample oppure se loro devono avere la
% conoscenza della traiettoria nominale a priori. 
% io vorrei far si che tutti sanno la traiettoria a priori o almeno
% il percorso geometrico, ma volgio dire nella tesi che 
% la conoscenza REALE della traiettoria del leader in un determinato periodo temporale 
% è indispensabile per manovre come (merge e split) cambio corsia.
            
            else  % se invece il veicolo considerato non è un leader:

                if obj.first_access    % se è la prima volta che viene chiamata
                    obj.last_Rx=Rx;
                    
                else %se invece è stata chiamata altre volte:
                    %calcola Qos per leader
                    

                    deltaT_lead=obj.QoS_evaluator( Rx, 'lead');
                    deltaT_pred=obj.QoS_evaluator( Rx, 'pred');
                    deltaT_predpred=obj.QoS_evaluator( Rx, 'predpred');

                    if obj.debug_QoS
                     disp('QoS levels after update')
                     disp(obj.QoS)
                     fprintf('deltaT_lead = %d\t',round(deltaT_lead,2))
                     fprintf('deltaT_pred = %d\t',round(deltaT_pred,2))                    
                     fprintf('deltaT_predpred = %d\n',round(deltaT_predpred,2))
                    end
                end
                
            
            
            
            end

            

            
                






            %controllore attuale per runnare la sim
            % === Legge "stupidissima" ===
            u = obj.v_ref / 40;

            %fprintf('Per vedere cosa manda il veicolo %d alla rete',obj.id)
            %fprintf('Controller %d',obj.id) 
            %fprintf('  sends cam/denm to OMNeT at time: %d\n',getCurrentTime(obj))

            % --- Costruisci TX come BUS tipato E RIEMPILOOOOO ---
            % Usa i template per garantire la tipizzazione corretta del bus
            Tx        = obj.TxTemplate;
            Tx.cam    = obj.CamTemplate;
            Tx.denm   = obj.DenmTemplate;


            % GENERAZIONE DEI CAM. 

            % Qui generazione parziale: Compila i pochi campi che vuoi davvero trasmettere (gli altri restano default)
            Tx.cam.id   = obj.id;
            Tx.cam.t_tx = getCurrentTime(obj);        % timestamp corrente
            Tx.cam.X    = x;
            Tx.cam.Y    = y_cartes;
            Tx.cam.vx   = v;

            Tx.cam_valid=true;  %IMPORTANTISSIMA, SEMPRE TRUE, necessaria per un controllo in OMNeTsis, 
            %si potrebbe anche levare perche tanto io assumo che i veicoli
            %alla rete tarsmettono sempre, è poi la rete che smista.

            % DENM lasciato vuoto/di default in questo stub
            % (se serve: Tx.denm.type = ..., Tx.denm.severity = ..., Tx.denm.t_tx = ...)

            %Tx.denm_valid=true %importantissimo per dichiarare la presenza
            %di un DENM alla rete OMNeT

            % From now the future Access will be not more the first.
            obj.first_access=false;
            
            %aggionrmaneto dell' ultimo pacchetto ricevuto
            %va fatto alla fine senno quando la rete trasmette sovrascrivi
            %il vecchio pacchetto con quello nuovo 
            if Rx.denm_valid 
                disp('DENM arrivato, ancora non configurati')
            end
            if Rx.cam_valid_lead 
                obj.last_Rx.cam_valid_lead = true;
                obj.last_Rx.cam_lead = Rx.cam_lead;
            end
            if Rx.cam_valid_pred 
                obj.last_Rx.cam_valid_pred = true;
                obj.last_Rx.cam_pred = Rx.cam_pred;
            end
            if Rx.cam_valid_predpred 
                obj.last_Rx.cam_valid_predpred = true;
                obj.last_Rx.cam_predpred = Rx.cam_predpred;
            end

            %degub dell' output
            %disp(Tx)
            %disp('Tx.cam:')
            %disp(Tx.cam)
        end

        function resetImpl(obj)
            % stati interni da azzerare (se presenti)
            obj.first_access=true;
            obj.QoS = struct( 'lead',    "operational", ...
            'pred',      "operational", ...
            'predpred',  "operational" );
        end

        % =================== Firma I/O ===================
        function n = getNumInputsImpl(~),  n = 2; end    % Rx (bus), y (2x1)
        function n = getNumOutputsImpl(~), n = 2; end    % u (1x1), Tx (bus)

        % =================== Propagazione OUTPUT ===================
        function [szU, szTx] = getOutputSizeImpl(~)
            szU  = [1 1];  % scalare
            szTx = [1 1];  % i bus si dichiarano [1 1]
        end

        function [dtU, dtTx] = getOutputDataTypeImpl(~)
            dtU  = 'double';
            dtTx = 'Bus: Bus_V2X_TX';
        end

        function [cU, cTx] = isOutputComplexImpl(~)
            cU  = false;
            cTx = false;
        end

        function [fU, fTx] = isOutputFixedSizeImpl(~)
            fU  = true;
            fTx = true;
        end

        % =================== Propagazione INPUT ===================
        function [szRx, szY] = getInputSizeImpl(~)
            szRx = [1 1];   % bus dichiarato [1 1]
            szY  = [3 1];   % vettore 3x1  %x,y,v
        end

        function [dtRx, dtY] = getInputDataTypeImpl(~)
            dtRx = 'Bus: Bus_OMNeT_Veh';
            dtY  = 'double';
        end

        function [cRx, cY] = isInputComplexImpl(~)
            cRx = false; cY = false;
        end

        function [fRx, fY] = isInputFixedSizeImpl(~)
            fRx = true;  fY = true;
        end
    end



        methods(Access=private)
            %Il QoS funziona sempre, e calcola ad ogni passo il ritardo fra
            %l' ultimo pacchetto ricevuto e quello ricevuto attualmente
            function time_diff=QoS_evaluator(obj, Rx, link_name)  
                % modifica direttamente lei la struct QoS
                % ritorna la diffrenza temporale per debug

            % QOS_EVALUATOR  Aggiorna lo stato QoS (operational/degraded/unsafe)
            %                per il link specificato (leader, pred, predpred)
            %
            % USO:
            %   obj = QoS_evaluator(obj, Rx, 'leader');
            %
            % INPUT:
            %   obj        : istanza del controller (con campi last_Rx e QoS)
            %   Rx         : struct bus con campi cam_valid_<link> e cam_<link>.t_tx
            %   link_name  : 'leader' | 'pred' | 'predpred'
            %
            % OUTPUT:
            %   obj.QoS.(link_name) aggiornato secondo la logica dei tempi di CAM.
            

            % Verifica che il link_name sia valido
            valid_links = {'lead','pred','predpred'};
            assert(ismember(link_name, valid_links), ...
                'QoS_evaluator: invalid link_name "%s"', link_name);
            
            % Costruisci nomi dinamici dei campi
            cam_valid_field = sprintf('cam_valid_%s', link_name);
            cam_field       = sprintf('cam_%s', link_name);
            
            % Calcola il tempo differenziale rispetto all’ultimo CAM ricevuto
            if isfield(Rx, cam_valid_field) && Rx.(cam_valid_field)
                % Ricezione valida → tempo tra ultimo e nuovo CAM
                time_diff = Rx.(cam_field).t_tx - obj.last_Rx.(cam_field).t_tx;
            else
                % Nessun nuovo CAM ricevuto → tempo da ultimo CAM alla simulazione attuale
                time_diff = getCurrentTime(obj) - obj.last_Rx.(cam_field).t_tx;
            end
            
            % Applica le soglie (in multipli di Ts_cam)
            if time_diff <= 0.299 
                obj.QoS.(link_name) = 'operational';
                disp('update to operational')
            elseif time_diff >= 0.300  && time_diff <= 0.799
                obj.QoS.(link_name) = 'degraded';
                disp('update to degraded')
            elseif time_diff >= 0.800
                obj.QoS.(link_name) = 'unsafe';
                disp('update to unsafe')
            end


        end
        
    end
end

% ---- Utility locale per campi opzionali del bus ----
function v = safeField(s, name, default)
if isfield(s, name) && ~isempty(s.(name))
    v = s.(name);
else
    v = default;
end
end



