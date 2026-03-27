% file: ActorBusSource.m
classdef ActorBusSource < matlab.System
% Genera a ogni step un struct compatibile con BusActor e lo emette come bus
% Nessun input, una sola uscita (Bus: BusActor)

  properties(Nontunable)
    Ts = 0.01;   % Sample time [s]
  end
  properties(Access=private)
    k  % contatore di step
    y_bus
  end

  methods(Access=protected)

    function setupImpl(obj)
      obj.k = double(0);
      obj.y_bus = Simulink.Bus.createMATLABStruct('BusActors');
    end

    function y = stepImpl(obj)
      % tempo simulazione (solo interno al blocco)
      t = double(obj.k * obj.Ts);   % double

      % --- QUI fai i tuoi "lavori" sull'attore --------------------------
      obj.y_bus.Time= t;
      N=6;
      obj.y_bus.NumActors=N;
      for i=1:N
        obj.y_bus.Actors(i).ActorID = double(i);
        obj.y_bus.Actors(i).Position=[1+i*10,0,0];
        obj.y_bus.Actors(i).Velocity=[0,0,0];
      end
      %aggiorna solo il tempo e basta

      % Aggiorna stato discreto
      obj.k = obj.k + 1;

      y=obj.y_bus;
      disp('print actors bus')
      disp(obj.y_bus)
      for i=1:N
       fprintf('print actor-%d bus\n',i)
       disp(obj.y_bus.Actors(i))
      end

    end

    function resetImpl(obj)
      obj.k = double(0);
    end

    function sts = getSampleTimeImpl(obj)
      sts = createSampleTime(obj, 'Type','Discrete', 'SampleTime',obj.Ts);
    end

    % ---- Dichiarazione formale dell'uscita come BUS ---------------------
    function out = getOutputSizeImpl(~)
      out = [1 1];                % il bus viaggia come scalare "contenitore"
    end
    function out = getOutputDataTypeImpl(~)
      out = 'Bus: BusActors';      % IMPORTANTISSIMO: nome del bus nel workspace
    end
    function out = isOutputComplexImpl(~),   out = false; end
    function out = isOutputFixedSizeImpl(~), out = true;  end
  end
end
