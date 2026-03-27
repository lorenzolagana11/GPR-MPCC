% function build_buses(Nh)
% if nargin==0, Nh=10; end  % orizzonte forecast (stub)
% % CAM (stato essenziale + forecast opzionale)
% e = Simulink.BusElement; e.Name='id';             elems = e;
% e = Simulink.BusElement; e.Name='t_tx';           elems(end+1)=e;
% e = Simulink.BusElement; e.Name='X';              elems(end+1)=e;
% e = Simulink.BusElement; e.Name='Y';              elems(end+1)=e;
% e = Simulink.BusElement; e.Name='vx';             elems(end+1)=e;
% e = Simulink.BusElement; e.Name='vy';             elems(end+1)=e;
% e = Simulink.BusElement; e.Name='phi';            elems(end+1)=e;
% e = Simulink.BusElement; e.Name='mu_path'; e.Dimensions=[Nh,1]; elems(end+1)=e;
% e = Simulink.BusElement; e.Name='sig_path'; e.Dimensions=[Nh,1]; elems(end+1)=e;
% Bus_CAM = Simulink.Bus; Bus_CAM.Elements = elems; assignin('base','Bus_CAM',Bus_CAM);
% 
% % DENM
% e2 = Simulink.BusElement; e2.Name='type';
% e3 = Simulink.BusElement; e3.Name='severity';
% e4 = Simulink.BusElement; e4.Name='t_tx';
% Bus_DENM = Simulink.Bus; Bus_DENM.Elements = [e2 e3 e4]; assignin('base','Bus_DENM',Bus_DENM);
% 
% % QoS/Outage (per link)
% q1 = Simulink.BusElement; q1.Name='missed';
% q2 = Simulink.BusElement; q2.Name='emaDelay';
% q3 = Simulink.BusElement; q3.Name='emaLoss';
% Bus_QoS = Simulink.Bus; Bus_QoS.Elements = [q1 q2 q3]; assignin('base','Bus_QoS',Bus_QoS);
% 
% disp('[OK] Buses in base workspace.');
% end



function build_buses(N_pred_horizon)
%BUILD_BUSES_BUSIFIED Define bus objects for V2X messages (CAM, DENM, QoS)
% and the nested RX/TX buses used at the Vehicle subsystem interface.

if nargin==0, N_pred_horizon = 20; end


% in a Simulink.BusElement: 
%       Default data_type = double
%       Defual Dimension = Scalar

%%====================================================
% CAM_BUS creation, fields:
%==================================
% id       -> Type: double (it must be a int)
% t_tx     -> Type: double
% X        -> Type: double
% xdot     -> Type: double
% Y        -> Type: double
% ydot     -> Type: double
% yaw      -> Type: double
% mu_path  -> Type: dim[N_pred_horizon,6] double
% sig_path -> Type: dim[N_pred_horizon,6] double
%====================================================
e = Simulink.BusElement; e.Name='id';             elems=e;
e = Simulink.BusElement; e.Name='t_tx';           elems(end+1)=e; 
e = Simulink.BusElement; e.Name='X';              elems(end+1)=e;
e = Simulink.BusElement; e.Name='Y';              elems(end+1)=e;
e = Simulink.BusElement; e.Name='yaw';            elems(end+1)=e;
e = Simulink.BusElement; e.Name='vx';             elems(end+1)=e;
e = Simulink.BusElement; e.Name='vy';             elems(end+1)=e;
e = Simulink.BusElement; e.Name='yaw_rate';       elems(end+1)=e; 
e = Simulink.BusElement; e.Name='mu_path';        e.Dimensions=[2,N_pred_horizon]; elems(end+1)=e;
e = Simulink.BusElement; e.Name='sig_path';       e.Dimensions=[2,N_pred_horizon]; elems(end+1)=e;
Bus_CAM = Simulink.Bus; Bus_CAM.Elements = elems;
assignin('base','Bus_CAM',Bus_CAM);

%%================================================
% DENM_BUS creation, fields:
%==================================
% id         -> Type: double (it must be a int)
% type       -> Type: double
% severity   -> Type: double
% t_tx       -> Type: double
% is_sender  -> Type: boolean
%================================================
d = Simulink.BusElement; d.Name  = 'id';        dElems = d;
d = Simulink.BusElement; d.Name  = 'type';            dElems(end+1) = d;
d = Simulink.BusElement; d.Name  = 'severity';        dElems(end+1) = d;
d = Simulink.BusElement; d.Name  = 't_tx';            dElems(end+1) = d;
d = Simulink.BusElement; d.Name  = 'is_sender'; d.DataType = 'boolean'; dElems(end+1) = d;
Bus_DENM = Simulink.Bus; Bus_DENM.Elements = dElems;
assignin('base','Bus_DENM',Bus_DENM);

% --------- QoS ---------
%q = Simulink.BusElement; q.Name='missed';        qElems = q;
%q = Simulink.BusElement; q.Name='emaDelay';      qElems(end+1)=q;
%q = Simulink.BusElement; q.Name='emaLoss';       qElems(end+1)=q;
%Bus_QoS = Simulink.Bus; Bus_QoS.Elements = qElems;
%assignin('base','Bus_QoS',Bus_QoS);

%% =============================================================
% Bus_OMNeT-to-Veh creation ---- name= 'Bus_OMNeT_Veh', fields:
% ==================================
% cam_lead -> Type BUS: BUS_CAM
% cam_pred -> Type BUS: BUS_CAM
% cam_predpred -> Type BUS: BUS_CAM
%
% cam_valid_lead -> Type: boolean
% cam_valid_pred -> Type: boolean
% cam_valid_predpred -> Type: boolean
% denm_valid -> Type: boolean
%
% N DENM fields, because it can be send by everyone
% rx_denm_veh_i -> Type BUS: BUS_DENM
% ============================================================

P = evalin('base','P'); N = P.num_veh;

bus_elements=[]; %Construt the bus

%add cam of leader
veh_rx_cam_lead      = Simulink.BusElement; veh_rx_cam_lead.Name  = 'cam_lead';    
veh_rx_cam_lead.DataType  = 'Bus: Bus_CAM'; 
bus_elements=[bus_elements veh_rx_cam_lead];

%add cam of pred
veh_rx_cam_pred      = Simulink.BusElement; veh_rx_cam_pred.Name  = 'cam_pred';    
veh_rx_cam_pred.DataType  = 'Bus: Bus_CAM'; 
bus_elements=[bus_elements veh_rx_cam_pred];

%add cam of predpred
veh_rx_cam_predpred  = Simulink.BusElement; veh_rx_cam_predpred.Name  = 'cam_predpred';  
veh_rx_cam_predpred.DataType  = 'Bus: Bus_CAM'; 
bus_elements=[bus_elements veh_rx_cam_predpred];

%add flag, 1 = presence of cam leader
veh_rx_cam_valid_lead    = Simulink.BusElement; veh_rx_cam_valid_lead.Name    = 'cam_valid_lead';
veh_rx_cam_valid_lead.DataType='boolean';
bus_elements=[bus_elements veh_rx_cam_valid_lead];

%add flag, 1 = presence of cam pred
veh_rx_cam_valid_pred    = Simulink.BusElement; veh_rx_cam_valid_pred.Name    = 'cam_valid_pred';    
veh_rx_cam_valid_pred.DataType='boolean';
bus_elements=[bus_elements veh_rx_cam_valid_pred];

%add flag, 1 = presence of cam predpred
veh_rx_cam_valid_predpred    = Simulink.BusElement; veh_rx_cam_valid_predpred.Name    = 'cam_valid_predpred';    
veh_rx_cam_valid_predpred.DataType='boolean';
bus_elements=[bus_elements veh_rx_cam_valid_predpred];

%add flag, 1 = presence of denm in general
veh_rx_denm_valid   = Simulink.BusElement; veh_rx_denm_valid.Name   = 'denm_valid';   
veh_rx_denm_valid.DataType='boolean';
bus_elements=[bus_elements veh_rx_denm_valid];

% Generates the slots for the DENMs
%   these can be sent from any vehicle to any other vehicle.
for k = 1:N
    e = Simulink.BusElement;
    e.Name     = sprintf('rx_denm_veh%d', k);
    disp(e.Name)
    e.DataType = 'Bus: Bus_DENM';
    bus_elements = [bus_elements e];
end

Bus_OMNeT_Veh = Simulink.Bus;  Bus_OMNeT_Veh.Elements = bus_elements;
assignin('base','Bus_OMNeT_Veh',Bus_OMNeT_Veh);


%% ==========================================================
% Vehicle-to-OMNeT creation ---- name= 'Bus_V2X_TX', fields:
% ==================================
% tx_cam -> Type BUS: BUS_CAM
% tx_denm -> Type BUS: BUS_DENM
% tx_cam_valid -> Type: boolean
% tx_denm_valid -> Type: boolean
% ==========================================================
tx_cam  = Simulink.BusElement; tx_cam.Name  = 'cam';  tx_cam.DataType  = 'Bus: Bus_CAM';
tx_denm = Simulink.BusElement; tx_denm.Name = 'denm'; tx_denm.DataType = 'Bus: Bus_DENM';
tx_cam_valid    = Simulink.BusElement; tx_cam_valid.Name    = 'cam_valid';    tx_cam_valid.DataType='boolean';
tx_denm_valid   = Simulink.BusElement; tx_denm_valid.Name   = 'denm_valid';   tx_denm_valid.DataType='boolean';
Bus_V2X_TX = Simulink.Bus; Bus_V2X_TX.Elements = [tx_cam_valid tx_denm_valid tx_cam tx_denm];
assignin('base','Bus_V2X_TX',Bus_V2X_TX);



%% Bus singolo attore
BusActorsActors = Simulink.Bus;
f = Simulink.BusElement; f.Name='ActorID';         f.DataType='double';  f.Dimensions=[1 1]; BusActorsActors.Elements(end+1)=f;
f = Simulink.BusElement; f.Name='Position';        f.DataType='double'; f.Dimensions=[1 3]; BusActorsActors.Elements(end+1)=f;
f = Simulink.BusElement; f.Name='Velocity';        f.DataType='double'; f.Dimensions=[1 3]; BusActorsActors.Elements(end+1)=f;
f = Simulink.BusElement; f.Name='Roll';            f.DataType='double'; f.Dimensions=[1 1]; BusActorsActors.Elements(end+1)=f;
f = Simulink.BusElement; f.Name='Pitch';           f.DataType='double'; f.Dimensions=[1 1]; BusActorsActors.Elements(end+1)=f;
f = Simulink.BusElement; f.Name='Yaw';             f.DataType='double'; f.Dimensions=[1 1]; BusActorsActors.Elements(end+1)=f;
f = Simulink.BusElement; f.Name='AngularVelocity'; f.DataType='double'; f.Dimensions=[1 3]; BusActorsActors.Elements(end+1)=f;
assignin('base','BusActorsActors',BusActorsActors);
% Bus collezione con array 1×N di attori

BusActors = Simulink.Bus;
e = Simulink.BusElement; e.Name='NumActors'; e.DataType='double'; e.Dimensions=[1 1];         BusActors.Elements(end+1)=e;
e = Simulink.BusElement; e.Name='Time';      e.DataType='double'; e.Dimensions=[1 1];         BusActors.Elements(end+1)=e;
e = Simulink.BusElement; e.Name='Actors';    e.DataType='Bus: BusActorsActors'; e.Dimensions=[N 1]; BusActors.Elements(end+1)=e;
assignin('base','BusActors',BusActors);

%% ==========================================================
% Vehicle-state_BUS creation ---- name= 'Bus_VehState', fields:
% ==================================
% X -> Type: double
% Y -> Type: double
% yaw -> Type: double
% vx -> Type: double
% vy -> Type: double
% yaw_rate/omega -> Type: double
% ==========================================================

X  = Simulink.BusElement;       X.Name  = 'X';      X.DataType='double';
Y  = Simulink.BusElement;       Y.Name  = 'Y';      Y.DataType='double';
yaw  = Simulink.BusElement;     yaw.Name  = 'yaw';    yaw.DataType='double';
vx  = Simulink.BusElement;      vx.Name  = 'vx';     vx.DataType='double';
vy  = Simulink.BusElement;      vy.Name  = 'vy';     vy.DataType='double';
yaw_rate  = Simulink.BusElement;   yaw_rate.Name  = 'yaw_rate';  yaw_rate.DataType='double';
Bus_VehState = Simulink.Bus; 
Bus_VehState.Elements = [X Y yaw vx vy yaw_rate];
assignin('base','Bus_VehState',Bus_VehState);



disp('[OK] Busified V2X buses created: Bus_CAM, Bus_DENM, Bus_QoS, Bus_OMNeT_Veh, Bus_V2X_TX');
end