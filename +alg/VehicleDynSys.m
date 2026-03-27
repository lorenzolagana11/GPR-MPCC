classdef VehicleDynSys < matlab.System 
% setupImpl viene chiamato all’avvio della simulazione (una volta per istanza).
% stepImpl viene chiamato a ogni passo di campionamento del blocco (ogni Ts).
% resetImpl viene chiamato quando resetti il blocco/simulazione (o se usi un Reset port).


    % Discreto, Ts da base workspace P.Ts.
    % Input:  u (1x1)  [m/s^2] desiderata/forzata
    % Output: y (2x1)  [x; v]
    properties(Nontunable)
        m = 1300;       % massa [kg]
        c = 0.0;        % attrito lineare [N·s/m] (0 per demo)
        Ts = 0.01;      % verrà aggiornato da P.Ts se presente
        
        id = 0;          % indice del veicolo
        x0 = 0;          % x0 posizione assoluta iniziale (da X0(i))
        y0 = 0;          % y0 posizione assoluta iniziale (da X0(i))
        yaw0_deg = 0;    % yaw0_deg (se ti serve)
        v0 = 0;
    end

    properties(Access=private)
        x;  % posizione [m]
        y;  % posizine y [m]
        v;  % velocità [m/s]
    end

    methods(Access=protected)
        function setupImpl(obj)
            if evalin('base','exist(''P'',''var'')'), obj.Ts = evalin('base','P.Ts_ctrl'); end
            % Init a zero per demo (puoi leggere condizioni iniziali dal base)
            %disp('Vehicle_class - setupImpl')
            obj.x = obj.x0;
            obj.y = obj.y0; 
            obj.v = obj.v0;
        end

        function y = stepImpl(obj, u)
            % Dinamica discreta (Euler) molto semplice: v_{k+1} = v_k + Ts*(u - c/m*v_k)
            a = u - (obj.c/obj.m)*obj.v;
            obj.v = obj.v + obj.Ts * a;
            obj.x = obj.x + obj.Ts * obj.v;
            obj.y = obj.y0;
            y = [obj.x; obj.y ;obj.v]; %x,y,v
        end

        function resetImpl(obj)
            disp('Vehicle_class - resetImpl(obj)')
            obj.x = obj.x0; 
            obj.y = obj.y0;
            obj.v = obj.v0;
        end

        % --- Propagazione dimensioni e sample time ---
        function sz = getOutputSizeImpl(~)
            sz = [3 1]; %x y v
        end
        function dt = getOutputDataTypeImpl(~)
            dt = 'double';
        end
        function cplx = isOutputComplexImpl(~)
            cplx = false;
        end
        function s = getNumInputsImpl(~),  s = 1; end
        function s = getNumOutputsImpl(~), s = 1; end
        function flag = isOutputFixedSizeImpl(~), flag = true; end
        function sts = getSampleTimeImpl(obj), sts = createSampleTime(obj,'Type','Discrete','SampleTime',obj.Ts); end
    end
end
