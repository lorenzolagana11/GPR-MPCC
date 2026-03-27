function P = init_params()
% --- campionamenti ---
P.Ts_cam    = 0.10;   % s, CAM 10 Hz
P.Ts_denm   = 0.05;   % s, ripetizione DENM
P.Tsim      = 200.0;   % s, durata test
P.Ts        = 0.05;
P.Ts_MPC    = 0.1;
P.pred_horiz= 20;

% --- GDU soglie su CAM mancati (stile Hasan: fair=2, poor=8) ---
P.GDU.fair_missed = 3;
P.GDU.poor_missed = 8;

% --- topologie nominali ---
P.topology_nominal = 'LPF';    % LPF in nominale
P.gap = struct('d0',5.0,'d1',6.5,'d2',8.0); % m (esempio)

% --- veicoli ---
P.num_veh = 4;                      % LV + 3 follower
P.init_gap = 20.0;             % m




assignin('base','P',P);
end
