function run_first()
% === Aggiungi CasADi alla path ===
addpath('C:\casadi-3.7.2-windows64-matlab2018b'); 
import casadi.*


GP_debug=true;

% Params
P = scripts.init_params();            % no scripts., plain call
N_pred_horizon=P.pred_horiz;
scripts.build_buses(N_pred_horizon);
%scripts.make_vehicle_ref_model();

% === Carica mappa dal DSD (funzione .m) ===
mapFcnName = 'Raccordo_Leti_Map_DSD';   % adatta al nome che hai
assert(exist([mapFcnName '.m'],'file')==2, 'Non trovo %s.m.', mapFcnName);
scn = feval(mapFcnName);
N=P.num_veh;

targetNames = {
 'Laterale_roma_fiumicino_p1' % width 3.6m
 'Laterale_roma_fiumicino_p2'
 'Laterale_roma_fiumicino_p3'
 'Laterale_roma_fiumicino_p4'
 'GRA_lat_p1'  % width 4.65m
 'GRA_lat_p2'  % width 3.6m
 'GRA_lat_p3'
 'GRA_lat_p4'
 'GRA_lat_p5'
 'Grande_Raccordo_Anulare_p5'
};

w=3.6;
w_GRA_lat_p1=4.65;  
%======  l' ordine è definito come l'ordine delle strade nel DSD toolbox =======
offset_vector=[w/2;... % 'Laterale_roma_fiumicino_p1'
                w;...  % 'Laterale_roma_fiumicino_p2'
                 1;...   % 'GRA_lat_p1'  %width of the road=4.65;
                w/2;...   % 'GRA_lat_p2'
                w/2;...   % 'GRA_lat_p3'
                w/2;...   % 'GRA_lat_p4'
                w/2;...   % 'Grande_Raccordo_Anulare_p5'
                w/2;... % 'Laterale_roma_fiumicino_p3'
                 0;...   % 'Laterale_roma_fiumicino_p4'
                 0];     % 'GRA_lat_p5'

%[XY_ref, s_ref, ax] = world.plot_reference_from_mapfile(mapFcnName, targetNames, 1.0,offset_vector);
ref = world.generate_reference_from_map(mapFcnName, targetNames, 0.5, offset_vector);
assignin('base','ref',ref);
    % reference_centerline = struct( ...
    %     'XY',   XY_ref, ...          % [N×2]
    %     's',    s_ref,  ...          % [N×1]
    %     'ds',   ds,     ...          % scalare
    %     'phi',  phi_ref, ...         % [N×1] heading (rad)
    %     't',    t_hat,   ...         % [N×2] versore tangente
    %     'n',    n_hat,   ...         % [N×2] versore normale
    %     'kappa',kappa    ...         % [N×1] curvatura
    % );

ax = world.plot_reference(mapFcnName, ref);
% disp('output di pose_from_s - s=10.2')
% [XYq, phiq, tq, nq, kappaq]=world.pose_from_s(ref,10.2)
% for i=2200:2800
%     disp('Prova delle funzioni----')
%     fprintf('s-vera: %d\n',i)
%     disp('posa e altro estratti tarmite pose_from_S')
%     [XYq, phiq, tq, nq, kappaq]=world.pose_from_s(ref,i);
%     fprintf('curvature-> kappa_%d:',i);disp(kappaq);
%     p=XYq;
%     disp('s ricavata a partire dallo stesso punto')
%     [s_star, e_c, idx_nearest] = world.project_point_on_reference(p, ref.XY, ref.s, false)
%     [s_star, e_c, idx_nearest] = world.project_point_on_reference_fast(p, ref.XY, ref.s, false)
% end


%generation of vehicles in the scenario
Leader_init_XY = [-1830, 171];
[s_star, e_c] = world.project_point_on_reference(Leader_init_XY, ref.XY, ref.s, false);

spacing = P.init_gap;
for i = 1:N
    [XY_proj, yaw0, t_hat, n_hat] = world.pose_from_s(ref, s_star);
    X = XY_proj(1);
    Y = XY_proj(2);

    Veh(i) = vehicle(scn, ...
        'ClassID', 1, ... % All cars
        'Name', sprintf('Vehicle_%d', i), ...
        'Position', [X Y 0], ...
        'Yaw', rad2deg(yaw0), 'Velocity', [22 0 0]);
    
    s_star = s_star-spacing;
end
egoIdx = 1;                          % scegli quale veicolo vuoi come ego
egoID  = Veh(egoIdx).ActorID;        % <- questo è l'ID da usare come "ego"

assignin('base','scn',scn);
assignin('base','Veh',Veh);          % mettilo nel workspace per maketopmodel
assignin('base','egoID',egoID);      % mettilo nel workspace per maketopmodel


% % === Sensors per vehicle ===
% === BDL ====
% Nw_BDL = zeros(4);
% Nw_BDL(2,[1 3])     = [0.3 0.7];      % veicolo 2 ascolta (1,3)
% Nw_BDL(3,[1 2 4])   = [0.3 0.4 0.3];  % veicolo 3 ascolta (1,2,4)
% Nw_BDL(4,[1 3])     = [0.3 0.7];      % veicolo 4 ascolta (1,3)


%==== FPL ====
Nw = zeros(4);
Nw(2,1)   = 1;           % v2 segue solo 1
Nw(3,[1 2]) = [0.5 0.5];   % v3 segue 1 e 2
Nw(4,[1 3]) = [0.4 0.6];   % v4 segue 1 e 3
assignin('base','Nw',Nw);

% Nw = zeros(3);
% Nw(2,1)   = 1.0;           % v2 segue solo 1
% Nw(3,[1 2]) = [0.2 0.8];   % v3 segue 1 e 2
% assignin('base','Nw',Nw);


%needed to pass information to VehicleDyn blocks
X0 = zeros(1,N); Y0 = zeros(1,N); Yaw0 = zeros(1,N);
for i = 1:N
    X0(i)   = Veh(i).Position(1);
    Y0(i)   = Veh(i).Position(2);
    Yaw0(i) = Veh(i).Yaw;
end
assignin('base','X0',X0);
assignin('base','Y0',Y0);
assignin('base','Yaw0',Yaw0)



%======== Load the GRP model ============
S  = load('C:\Users\loren\Desktop\SIM-TESI\matlab_14-10\matlab_tesi_with_GP_vfast_33_casadi\+GRP\gp_Fx_delta_model.mat','GP','DS');
% Estrai le variabili che ti servono
GP = S.GP;
assignin('base','GP',GP);
DS = S.DS;
assignin('base','DS',DS);

if(GP_debug)
    GRP.validate_gp_fit(GP, DS);
end


% === Costruisci & simula il top model ===
profiles = actorProfiles(scn);
scripts.make_top_model(P,ref);
%set_param('platoon_top','StopTime',num2str(P.Tsim));

sim('platoon_top');



disp('Simulazione completata. (La preview 2D/3D si chiuderà al termine dello scenario)');

end
