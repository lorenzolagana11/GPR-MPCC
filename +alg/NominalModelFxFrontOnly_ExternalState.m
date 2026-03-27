classdef NominalModelFxFrontOnly_ExternalState < matlab.System
    % Modello nominale discreto one-step (senza stato interno).
    %
    % Input:
    %   Xk, Yk, phik, vxk, vyk, omk : stato PLANT attuale (k)
    %   Fx_front, delta             : ingressi reali al plant (k)
    %
    % Output:
    %   x_nom (6x1) = [X1; Y1; phi1; vx1; vy1; om1]
    %
    % Questo permette di confrontare x_{k+1}^{plant} con x_{k+1}^{nom}
    % dato che entrambi partono da x_k^{plant} e u_k reali.

    properties
        Ts  (1,1) double = 0.05;     % passo [s]

        % struct parametri da passare a f_nom_next_Fx_frontOnly
        % (se vuoto, usa i default dentro la funzione)
        par (1,1) struct = struct();
    end

    methods (Access = protected)

        function setupImpl(~)
            if evalin('base','exist(''P'',''var'')')
                P = evalin('base','P');
                if isfield(P,'Ts'),      obj.Ts      = P.Ts;      end
            end
            % Nessuna init particolare: stateless
        end

        function resetImpl(~)
            % Nessun reset: stateless
        end

        % ======================= STEP ===================================
        function x_nom = stepImpl( ...
                obj, Xk, Yk, phik, vxk, vyk, omk, Fx_front, delta)

            % Stato PLANT attuale a k
            xk = [Xk; Yk; phik; vxk; vyk; omk];

            % Ingresso reale a k
            uk = [Fx_front; delta];

            % Nominale one-step (ESATTAMENTE lo stesso usato nel learning)
            xnext = alg.f_nom_next_Fx_frontOnly(xk, uk, obj.Ts, obj.par);

            % Uscita = vettore stato nominale a k+1 (6x1)
            x_nom = xnext(:);   % assicurati che sia colonna 6x1
        end

        % ====== INTERFACCIA SIMULINK: I/O ======
        function num = getNumInputsImpl(~)
            % [Xk,Yk,phik,vxk,vyk,omk,Fx_front,delta]
            num = 8;
        end

        function num = getNumOutputsImpl(~)
            % singolo vettore 6x1
            num = 1;
        end

        function out = getOutputSizeImpl(~)
            out = [6 1];
        end

        function out = getOutputDataTypeImpl(~)
            out = 'double';
        end

        function out = isOutputComplexImpl(~)
            out = false;
        end

        function out = isOutputFixedSizeImpl(~)
            out = true;
        end
        
        function sts = getSampleTimeImpl(obj)
        % Il controller viene eseguito con passo Ts (0.025 s)
            sts = createSampleTime(obj,  'Type',       'Discrete', 'SampleTime', obj.Ts);
        end

        % ====== ICONA BLOCCO ======
        function icon = getIconImpl(~)
            icon = "Nominal Fx-front only (one-step)";
        end
    end
end
