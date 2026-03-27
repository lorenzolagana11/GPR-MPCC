classdef UpdateScenarioFromY < matlab.System
% viz.UpdateScenarioFromY (zoom follow)
% Input: Y (2xN) con riga 1 = x, riga 2 = v (v non usata per disegno).

properties
    ShowPlot     (1,1) logical = true
    UseRelativeX (1,1) logical = false
    FollowIdx    (1,1) double  = 1      % veicolo da seguire (1 = leader)
    FollowWin    (1,1) double  = 120    % metà finestra [m]
    FollowAll    (1,1) logical = false  % adatta a tutto il platoon
    Margin       (1,1) double  = 20
    Nvis (1,1) double = 1;
end

properties(Access=private)
    scn
    Veh
    N
    X0
    Y0
    Yaw0deg
    Fig
    Ax
    stepCount_vis (1,1) double = 0;
end

methods (Static, Access=protected)
    function simMode = getSimulateUsingImpl, simMode = "Interpreted execution"; end
    function tf = supportsCodeGenerationImpl, tf = false; end
end

methods(Access=protected)

    function setupImpl(obj, Y)
        %#ok<*EMCA>
        coder.extrinsic('evalin','plot','figure','axes','hold','grid','axis', ...
                        'xlabel','ylabel','title','drawnow','xlim','ylim');

        if ~coder.target('MATLAB'); return; end

        obj.scn = evalin('base','scn');
        obj.Veh = evalin('base','Veh');
        obj.N   = numel(obj.Veh);

        obj.X0 = zeros(obj.N,1);
        obj.Y0 = zeros(obj.N,1);
        obj.Yaw0deg = zeros(obj.N,1);
        for i = 1:obj.N
            p = obj.Veh(i).Position;
            obj.X0(i)      = p(1);
            obj.Y0(i)      = p(2);
            obj.Yaw0deg(i) = obj.Veh(i).Yaw;
        end

        if obj.ShowPlot
            obj.Fig = figure('Name','Mappa DSD - Veicoli (da y)','NumberTitle','off');
            obj.Ax  = axes('Parent',obj.Fig);
            plot(obj.scn,'Parent',obj.Ax);
            hold(obj.Ax,'on'); grid(obj.Ax,'on'); axis(obj.Ax,'equal');
            xlabel(obj.Ax,'X [m]'); ylabel(obj.Ax,'Y [m]');
            title(obj.Ax,'Simulazione su mappa (XY) — UpdateScenarioFromY');

            if isempty(obj.FollowIdx) || obj.FollowIdx<1 || obj.FollowIdx>obj.N
                obj.FollowIdx = 1;
            end
            p0 = obj.Veh(obj.FollowIdx).Position;
            xlim(obj.Ax,[p0(1)-obj.FollowWin, p0(1)+obj.FollowWin]);
            ylim(obj.Ax,[p0(2)-obj.FollowWin, p0(2)+obj.FollowWin]);

            obj.Ax.XLimMode = 'manual';
            obj.Ax.YLimMode = 'manual';
            obj.Ax.DataAspectRatioMode    = 'manual';
            obj.Ax.PlotBoxAspectRatioMode = 'manual';
        end
    end

    function stepImpl(obj, Y)
        coder.extrinsic('updatePlots','drawnow','xlim','ylim');
        if ~coder.target('MATLAB'); return; end
    
        % --- parse Y come prima (3xN: X, Y, yaw) ---
        [r, c] = size(Y);
        Nwant  = obj.N;
    
        if r ~= 3
            error('UpdateScenarioFromY:BadInputSize', ...
                  'Atteso Y di dimensione 3xN = [X; Y; yaw]. Trovato %dx%d.', r, c);
        end
    
        M     = min(c, Nwant);
        Xrow  = Y(1,1:M);
        Yrow  = Y(2,1:M);
        YawRad= Y(3,1:M);
    
        % --- aggiorna SEMPRE la posa dei veicoli ---
        for i = 1:M
            Xw  = Xrow(i);
            Yw  = Yrow(i);
            psi = YawRad(i);      % rad
            obj.Veh(i).Yaw = psi * 180/pi;   % -> deg
                
            if ~isfinite(Xw) || ~isfinite(Yw) || ~isfinite(psi)
                continue;
            end
    
            obj.Veh(i).Position = [Xw, Yw, 0];
            obj.Veh(i).Yaw      = psi * 180/pi;
        end
    
        % --- contatore di visualizzazione ---
        obj.stepCount_vis = obj.stepCount_vis + 1;
    
        % Esegui la parte grafica solo ogni N step, ad es. N = 10
        Nvis = obj.Nvis;   % → con Ts=0.01 significa refresh ogni 0.1 s (10 Hz)
    
        if mod(obj.stepCount_vis, Nvis) ~= 0
            return;   % salta il disegno, ma la pose è comunque aggiornata
        end
    
        % --- da qui in giù: solo grafica, come prima ---
        if obj.ShowPlot
            updatePlots(obj.scn);
    
            if obj.FollowAll
                K  = M;
                Xs = zeros(1,K);
                Ys = zeros(1,K);
                for k = 1:K
                    pk   = obj.Veh(k).Position;
                    Xs(k)= pk(1);
                    Ys(k)= pk(2);
                end
                xl = [min(Xs)-obj.Margin, max(Xs)+obj.Margin];
                yl = [min(Ys)-obj.Margin, max(Ys)+obj.Margin];
                if diff(xl) < 1, xl = xl + [-0.5 0.5]; end
                if diff(yl) < 1, yl = yl + [-0.5 0.5]; end
                xlim(obj.Ax, xl); ylim(obj.Ax, yl);
            else
                idx = min(max(1,obj.FollowIdx), numel(obj.Veh));
                p   = obj.Veh(idx).Position;
                xlim(obj.Ax, [p(1)-obj.FollowWin, p(1)+obj.FollowWin]);
                ylim(obj.Ax, [p(2)-obj.FollowWin, p(2)+obj.FollowWin]);
            end
    
            drawnow limitrate nocallbacks
        end
    end


    function resetImpl(~)
    end

    % ---- Signature I/O ----
    function n = getNumInputsImpl(~),  n = 1; end
    function n = getNumOutputsImpl(~), n = 0; end
    function sz = getInputSizeImpl(~), sz = [-1 -1 -1]; end
    function dt = getInputDataTypeImpl(~), dt = 'double'; end
    function c  = isInputComplexImpl(~), c = false; end
    function f  = isInputFixedSizeImpl(~), f = false; end
end
end
