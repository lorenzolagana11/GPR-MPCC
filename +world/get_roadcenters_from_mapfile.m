function name2XYZ = get_roadcenters_from_mapfile(mfilePath, wanted,offset_vector)
% Estrae solo i segmenti con 'Name' presenti nella lista wanted
% e ignora tutto il resto.
%
% Input:
%   mfilePath : percorso del file .m esportato dal DSD
%   wanted    : cell array di nomi (es. {'Laterale_roma_fiumicino_p1', ...})
%
% Output:
%   name2XY   : Map('Name' -> [Nx2] XY)
    debug=true;

    assert(exist(mfilePath,'file')==2, 'File non trovato: %s', mfilePath);
    
    txt = fileread(mfilePath);

    j=1; % contatore per l'offset_vector
    d=0; %offset effettivo per singola trada, getsito da codice, prende i val dal vettore degli offset 
    % Trova tutti i blocchi roadCenters = [ ... ] dentro il file .m che
    % descrive il progetto
    centersPat = 'roadCenters\s*=\s*\[([^\]]+?)\];';
    centers = regexp(txt, centersPat, 'tokens', 'dotall');

    % Trova tutti i nomi associati alle chiamate road(... 'Name','XYZ');
    namePat = 'road\s*\(\s*scenario\s*,\s*roadCenters[^;]*?''Name'',\s*''(.*?)''\s*\)';
    names = regexp(txt, namePat, 'tokens', 'dotall');

    if debug
        %disp('Tutte le strade individuate')
        %disp(names) 
        %utile sono a fare un confronto fra strade tot e celle tot trovate
    end

    n = numel(centers); %numero di funzioni RoadCenters trovati 
    name2XYZ = containers.Map('KeyType','char','ValueType','any'); % inizializzazione della mappa di result

    for i = 1:n
        if i > numel(names) % prevenire bug, meno nomi che blocchi di codice -> salta
            continue;
        end
        nm = strtrim(names{i}{1}); %nome associato al blocco i-esimo (ripulito da spazi).
        if debug
            %disp('Nome strada letto')
            %disp(nm)
        end

        if ~ismember(nm, wanted) %se il nome non è tra quelli richiesti in wanted, salta.
            continue;
        end
        if debug
            disp('Nome strada individuato corretamente:')
            disp(nm)
            d=offset_vector(j,1)
        end
   

        coordStr = centers{i}{1}; %la substring con solo i numeri dentro
        nums = textscan(coordStr, '%f', 'Whitespace', " \n\t,;"); %nterpreta la stringa come sequenza di float separati da spazi, newline, tab, virgole o ;
        nums = nums{1}; % diventa un vettore numerico colonna di tutti i numeri in ordine.

        % Ogni punto dei roadCenters nel DSD è in formato tripla [x, y, z]
        if mod(numel(nums),3) ~= 0
            warning('Blocchi non multipli di 3 valori, salto road %d (%s).', i, nm);
            continue;  %Se il numero totale di valori non è multiplo di 3, il blocco è corrotto/inaspettato → warning e salta il segmento.
        end
        M = reshape(nums,3,[]).'; %Trasforma il vettore nums in una matrice [#punti × 3]

        d=offset_vector(j,1);

        X = M(2:end-1,1);
        Y = M(2:end-1,2);
        Z = M(2:end-1,3);
        %XYZ = M(2:end-1,1:3); 
        % ricostruisci la matrice N×3
        % calcola tangenti e normali (usando gradient per robustezza)
        dx = gradient(X);
        dy = gradient(Y);
        norm_t = hypot(dx, dy);
        t_hat = [dx./norm_t, dy./norm_t];     % versore tangente
        n_hat = [t_hat(:,2), -t_hat(:,1)];    % versore normale (a destra)
        
        % applica offset laterale
        X_off = X + d * n_hat(:,1);
        Y_off = Y + d * n_hat(:,2);
        
        XYZ = [X_off, Y_off, Z];
        name2XYZ(nm) = XYZ;

        
        plot(X,Y,'k--'); hold on;
        plot(X_off,Y_off,'r-');
        quiver(X,Y,n_hat(:,1),n_hat(:,2),0.5,'b');  % mostra le normali
        legend('Road center','Offset','Normal');
        title('Plor from get_road_centers')

        j=j+1;
        d=0;
    end

    if isempty(name2XYZ)
        warning('Nessuna strada trovata tra quelle richieste.');
    end
end
