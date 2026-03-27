%I veicoli inviano i pacchetti sempre a ogni Ts. Ma la rete OMNeT
% risponde solo ogni 100ms, 

%nota che c'è un piccolo bug. i veicoli alla prima botta simulativa
%trasmettono tutti 0.
%Questo signifca che i primi CAM ricevuti da OMNeT arrivano a 2*Ts e non a
%1*Ts

classdef OMNeTSimSys < matlab.System
    % Ingressi:  N porte, ognuna 'Bus: Bus_V2X_TX'
    % Uscite:    N porte, ognuna 'Bus: Bus_OMNeT_Veh'
    % Demo: i riceve (i-1) e (i-2) con ritardo Dk; leader non ha predecessori.
    % =========================
    % TEMPI DI CONSEGNA DEI CAM
    % t = 2*Ts = 0.05  (per l'hack iniziale)
    % t = k * Ts_cam   (k intero: 0, 0.1, 0.2, 0.3, ...)
    % ==========================================
    
    properties(Nontunable)
        N  = 4;
        Ts = 0.05;
        Ts_cam = 0.1;
        sim_time = 0;
    end

    properties(Access=private)
        % per simulare il comportamento della rete
        fc = 5.89e9;                  % [Hz] portante 5.89 GHz
        c  = physconst('LightSpeed'); % [m/s] velocità luce
        alpha = 2.0;                  % esponente FSPL (LOS freeway)
        Nakagami_m = 1.6;             % fading Nakagami-m (LOS freeway)
        tx_power = 20;                % [dBm] 100 mW (coerente con Hasan)
        tx_power_W = 0.1;             % [W]
        thermal_noise = 3.1623e-13;   % [W]   ≈ -95 dBm
        rx_sensibility = -94;         % [dBm]

        % ================== PARAMETRI PACCHETTO/MCS ==================
        packet_size     = 200;   % [Byte]
        plat_bit_rate   = 6e6;   % [bit/s] platoon
        NOplat_bit_rate = 3e6;   % [bit/s] non-platoon

        % ================== GEOMETRIA/COVERAGE ==================
        diametro_copertura = 300/1000;    % [km] span di carrier-sense (2*R_cs)
        k_CBR = 0.5;                     % [-] sensibilità collisioni (da calibrare)

        % Per far funzionare la rete
        idx
        CamT
        DenmT
        veh_rxT
        veh_txT
        bool_start = false;
        debug = false;

        %%% MODIFICATO: memoria dell'ultima CAM/DENM valida per ogni veicolo
        last_cam
        last_denm
    end

    methods(Access=protected)
        function setupImpl(obj)
            % Parametri da P (facoltativo)
            if evalin('base','exist(''P'',''var'')==1')
                P = evalin('base','P');
                if isfield(P,'N'),      obj.N      = P.N;       end
                if isfield(P,'Ts')    , obj.Ts     = P.Ts;      end
                if isfield(P,'Ts_cam'), obj.Ts_cam = P.Ts_cam;  end
            end

            n  = obj.nPorts();

            % Template tipati
            assert(evalin('base','exist(''Bus_CAM'',''var'')==1'),    'Bus_CAM mancante.');
            assert(evalin('base','exist(''Bus_DENM'',''var'')==1'),   'Bus_DENM mancante.');
            assert(evalin('base','exist(''Bus_V2X_TX'',''var'')==1'), 'Bus_V2X_TX mancante.');
            assert(evalin('base','exist(''Bus_OMNeT_Veh'',''var'')==1'), 'Bus_OMNeT_Veh mancante.');

            obj.CamT    = Simulink.Bus.createMATLABStruct('Bus_CAM');
            obj.DenmT   = Simulink.Bus.createMATLABStruct('Bus_DENM');
            obj.veh_txT = Simulink.Bus.createMATLABStruct('Bus_V2X_TX');
            obj.veh_rxT = Simulink.Bus.createMATLABStruct('Bus_OMNeT_Veh');

            %%% MODIFICATO: inizializza la memoria delle ultime CAM/DENM
            obj.last_cam  = repmat({obj.CamT},  1, n);
            obj.last_denm = repmat({obj.DenmT}, 1, n);
        end

        function varargout = stepImpl(obj, varargin)
            n  = obj.nPorts();

            % 1) Genera liste CAM/DENM partendo dalle ULTIME valide
            %%% MODIFICATO: si parte da last_cam / last_denm, non da template
            cam_list   = obj.last_cam;
            denm_list  = obj.last_denm;
            denm_valid = false(1,n);

            if obj.debug
                fprintf('\n\n--------------------------------------\n');
                fprintf('OMNeT_sim-> t: %.3f\n', getCurrentTime(obj));
                disp('ESTRAZIONE DEI DATI DAI CAM DEI VEICOLI (ricevitor part)');
            end

            % 1a) Aggiorna le liste con i CAM/DENM ricevuti IN QUESTO STEP
            for i = 1:n
                TXi = varargin{i};   % Bus_V2X_TX dell'i-esimo veicolo

                % --- CAM ---
                has_cam_struct = isfield(TXi,'cam') && ~isempty(TXi.cam);
                has_cam_valid  = isfield(TXi,'cam_valid') && TXi.cam_valid;

                % Considero "valida" una CAM se:
                %   - cam_valid == true, oppure
                %   - t_tx > 0 (per sicurezza se cam_valid non viene visto bene)
                t_tx_ok = false;
                if has_cam_struct && isfield(TXi.cam,'t_tx')
                    t_tx_ok = (TXi.cam.t_tx > 0);
                end

                if has_cam_struct && (has_cam_valid || t_tx_ok)
                    cam_list{i}      = TXi.cam;
                    obj.last_cam{i}  = TXi.cam;   %%% MODIFICATO: aggiorno memoria

                    if obj.debug
                        fprintf('[OMNeT] t=%.3f -> update last_cam{%d}: mu_path(1:2,1)=[%.2f, %.2f]\n', ...
                            getCurrentTime(obj), i, ...
                            cam_list{i}.mu_path(1,1), cam_list{i}.mu_path(2,1));
                    end
                end

                % --- DENM ---
                has_denm_struct = isfield(TXi,'denm') && ~isempty(TXi.denm);
                has_denm_valid  = isfield(TXi,'denm_valid') && TXi.denm_valid;

                if has_denm_struct && has_denm_valid
                    denm_list{i}     = TXi.denm;
                    denm_valid(i)    = true;
                    obj.last_denm{i} = TXi.denm;
                end
            end

            % 2) Valutazione delle distanze (serve per la rete, volendo)
            vehicle_distances_x = zeros(n,n);
            vehicle_distances_y = zeros(n,n);
            vehicle_distances   = zeros(n,n);

            for i = 1:n
                i_posx = cam_list{i}.X;
                i_posy = cam_list{i}.Y;
                for j = i:n
                    j_posx = cam_list{j}.X;
                    j_posy = cam_list{j}.Y;
                    dx = i_posx - j_posx;
                    dy = i_posy - j_posy;
                    vehicle_distances_x(i,j) = abs(dx);
                    vehicle_distances_y(i,j) = abs(dy);
                    vehicle_distances(i,j)   = sqrt(dx*dx + dy*dy);
                end
            end

            if obj.debug
                disp('vehicle_distances');
                disp(vehicle_distances);
            end

            % 3) Matrice di successo link (qui per ora fissa = 1 sopra diagonale)
            % In futuro puoi riattivare il modello FSPL/Nakagami ecc.
            % send_bool_mat = [0 1 1 ; ...
            %                  0 0 1 ; ...
            %                  0 0 0 ];
            send_bool_mat = [0 1 1 1; ...
                             0 0 1 0; ...
                             0 0 0 1;...
                             0 0 0 0];
            if obj.debug
                disp('SEND Bool Matrix');
                disp(send_bool_mat);
            end

            % 4) Hack per la prima trasmissione: abilita uno "start" a 2*Ts
            t_now = getCurrentTime(obj);
            if abs(t_now - 2*obj.Ts) < 1e-9
                obj.bool_start = true;
            else
                obj.bool_start = false;
            end

            % 5) Costruisci RX_i (Bus_OMNeT_Veh) per ogni veicolo
            RX = cell(1,n);

            for i = 1:n
                rx = obj.veh_rxT;

                % CAM templates
                rx.cam_valid_lead     = false;
                rx.cam_valid_pred     = false;
                rx.cam_valid_predpred = false;

                rx.cam_lead     = obj.CamT;
                rx.cam_pred     = obj.CamT;
                rx.cam_predpred = obj.CamT;

                % Invia CAM solo a ticks multipli di Ts_cam
                if abs(mod(t_now, obj.Ts_cam)) < 1e-6 || obj.bool_start

                    if i == 1
                        % Leader non riceve CAM "di controllo" (solo DENM)
                        % lascio i CAM vuoti

                    elseif i == 2
                        % Veicolo 2: leader come lead e pred
                        if send_bool_mat(1,2)
                            rx.cam_valid_lead = true;
                            rx.cam_lead       = cam_list{1};

                            rx.cam_valid_pred = true;
                            rx.cam_pred       = cam_list{1};

                            if obj.debug
                                fprintf('[OMNeT] t=%.3f -> Rx veh-2.cam_lead.mu_path(1:2,1) = [%.2f, %.2f]\n', ...
                                    t_now, rx.cam_lead.mu_path(1,1), rx.cam_lead.mu_path(2,1));
                            end
                        end

                    elseif i == 3
                        % Veicolo 3: leader come lead e predpred, 2 come pred
                        if send_bool_mat(1,3)
                            rx.cam_valid_lead     = true;
                            rx.cam_lead           = cam_list{1};
                            rx.cam_valid_predpred = true;
                            rx.cam_predpred       = cam_list{1};

                            if obj.debug
                                fprintf('[OMNeT] t=%.3f -> Rx veh-3.cam_lead.mu_path(1:2,1) = [%.2f, %.2f]\n', ...
                                    t_now, rx.cam_lead.mu_path(1,1), rx.cam_lead.mu_path(2,1));
                            end
                        end
                        if send_bool_mat(2,3)
                            rx.cam_valid_pred = true;
                            rx.cam_pred       = cam_list{2};
                        end

                    elseif i > 3
                        % Veicolo i>3: leader come lead, i-1 come pred, i-2 come predpred
                        if send_bool_mat(1,i)
                            rx.cam_valid_lead = true;
                            rx.cam_lead       = cam_list{1};
                        end
                        if send_bool_mat(i-1,i)
                            rx.cam_valid_pred = true;
                            rx.cam_pred       = cam_list{i-1};
                        end
                        if send_bool_mat(i-2,i)
                            rx.cam_valid_predpred = true;
                            rx.cam_predpred       = cam_list{i-2};
                        end
                    end
                end

                % DENM: copia nei campi rx_denm_veh1..N
                for k = 1:n
                    fld = sprintf('rx_denm_veh%d',k);
                    if isfield(rx,fld)
                        if denm_valid(k)
                            rx.(fld) = denm_list{k};
                        else
                            % lascia il default del template
                        end
                    end
                end

                RX{i} = rx;
            end

            varargout = RX;
        end

        function flag = isInputDirectFeedthroughImpl(~,~)
            % Rimane false per evitare loop diretti
            flag = false;
        end

        % ---------- Signature ----------
        function n = getNumInputsImpl(obj),  n = obj.nPorts();  end
        function n = getNumOutputsImpl(obj), n = obj.nPorts();  end

        function varargout = getInputSizeImpl(obj)
            varargout = repmat({[1 1]},1,obj.nPorts());
        end
        function varargout = getInputDataTypeImpl(obj)
            varargout = repmat({'Bus: Bus_V2X_TX'},1,obj.nPorts());
        end
        function varargout = isInputComplexImpl(obj)
            varargout = repmat({false},1,obj.nPorts());
        end
        function varargout = isInputFixedSizeImpl(obj)
            varargout = repmat({true},1,obj.nPorts());
        end

        function varargout = getOutputSizeImpl(obj)
            varargout = repmat({[1 1]},1,obj.nPorts());
        end
        function varargout = getOutputDataTypeImpl(obj)
            varargout = repmat({'Bus: Bus_OMNeT_Veh'},1,obj.nPorts());
        end
        function varargout = isOutputComplexImpl(obj)
            varargout = repmat({false},1,obj.nPorts());
        end
        function varargout = isOutputFixedSizeImpl(obj)
            varargout = repmat({true},1,obj.nPorts());
        end

        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, ...
                'Type',       'Discrete', ...
                'SampleTime', obj.Ts);
        end
    end

    methods(Access=private)
        function tf = isCamTick(obj, t)
            tol = max(1e-9, 1e-6*obj.Ts_cam);
            r   = mod(t, obj.Ts_cam);
            tf  = (r <= tol) || ((obj.Ts_cam - r) <= tol);
        end

        function n = nPorts(obj)
            if isnumeric(obj.N)
                n = double(obj.N);
            else
                n = str2double(string(obj.N));
            end
            if ~isfinite(n) || n < 1, n = 1; end
            n = floor(n);
        end

        function t = TsNum(obj)
            if isnumeric(obj.Ts)
                t = double(obj.Ts);
            else
                t = str2double(string(obj.Ts));
            end
            if ~isfinite(t) || t <= 0, t = 0.01; end
        end

        function k = DkNum(obj)
            if isnumeric(obj.Dk)
                k = double(obj.Dk);
            else
                k = str2double(string(obj.Dk));
            end
            if ~isfinite(k) || k < 1, k = 1; end
            k = floor(k);
        end
    end
end

function v = safeField(s, name, default)
if isfield(s,name) && ~isempty(s.(name))
    v = s.(name);
else
    v = default;
end
end
