function build_vdb_info_bus()
%BUILD_VDB_INFO_BUS Crea un bus Simulink con la stessa struttura
% dell'Info port del blocco "Vehicle Body 3DOF Single Track".
%
% Risultato: in base workspace avrai una variabile Bus_VDB_Info (Simulink.Bus)

    tmpModel = 'tmp_vdb3dof_info';

    % Pulisci se esiste già
    if bdIsLoaded(tmpModel)
        close_system(tmpModel,0);
    end
    if exist([tmpModel '.slx'],'file')
        delete([tmpModel '.slx']);
    end

    % 1) Nuovo model temporaneo
    new_system(tmpModel);
    open_system(tmpModel);

    % 2) Aggiungi il blocco Vehicle Body 3DOF
    vbPath = [tmpModel '/VehicleBody3DOF'];
    add_block('autolibshared/Vehicle Body 3DOF Single Track', vbPath, ...
              'Position',[100 80 350 260]);

    % *** PASSO IMPORTANTISSIMO ***
    % Imposta l'Info port come BUS (non vector).
    % Il nome esatto del parametro dipende dalla versione;
    % il modo più robusto è:
    dp = get_param(vbPath,'DialogParameters');
    % Trova il field che controlla il tipo di Info port
    infoField = '';
    candNames = fieldnames(dp);
    for k = 1:numel(candNames)
        name = candNames{k};
        if contains(lower(name),'info') && contains(lower(name),'out')
            infoField = name;
            break;
        end
    end
    if isempty(infoField)
        error('Non riesco a trovare il parametro per l''Info port. Apri il blocco a mano e leggi il nome del parametro in get_param.');
    end

    % In molte versioni il valore valido è tipo 'Bus' o 'Bus signal'
    set_param(vbPath, infoField, 'Bus');

    % 3) Crea un Outport "Info" e collegalo alla porta 1 del VDB
    outInfoPath = [tmpModel '/Info'];
    add_block('simulink/Ports & Subsystems/Out1', outInfoPath, ...
              'Position',[450 120 480 140]);

    add_line(tmpModel, 'VehicleBody3DOF/1', 'Info/1', 'autorouting','on');

    % 4) Aggiorna il modello (compilazione)
    set_param(tmpModel,'SimulationCommand','update');

    % 5) Crea il bus object a partire dall'OUTPORT, non dal blocco VDB
    busInfo = Simulink.Bus.createObject(tmpModel, outInfoPath);

    infoBusObj  = busInfo.busObject;
    infoBusName = busInfo.busName;   % tipicamente qualcosa tipo 'tmp_vdb3dof_info_Bus'

    % Rinomina in qualcosa di più carino
    infoBusObj.Name = 'Bus_VDB_Info';
    assignin('base', 'Bus_VDB_Info', infoBusObj);

    disp('[OK] Bus_VDB_Info creato in base workspace.');

    % 6) Pulisci il modello temporaneo
    close_system(tmpModel,0);
    delete([tmpModel '.slx']);
end
