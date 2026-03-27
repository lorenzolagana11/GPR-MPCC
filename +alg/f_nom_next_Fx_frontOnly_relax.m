function [xnext, alpha_f_sigma_next, alpha_r_sigma_next] = ...
    f_nom_next_Fx_frontOnly_relax(x,u,Ts,par,alpha_f_sigma,alpha_r_sigma)
% Stato:  x = [X Y phi vx vy omega]'
% Ingresso: u = [Fx_front delta]'
%
% Modello bicycle con gomme lineari + RELAXATION LENGTH sugli slip angle
% in stile blocco 3DOF VDB.

% ----- Parametri base veicolo -----
if nargin<4, par = struct(); end
m    = getd(par,'m',1300);
Iz   = getd(par,'Iz',2300);
lf   = getd(par,'lf',1.2);
lr   = getd(par,'lr',1.4);
Cf   = getd(par,'Cf',12e3);
Cr   = getd(par,'Cr',11e3);
rho  = getd(par,'rho',1.225);
CdA  = getd(par,'CdA',2);
Fr0  = getd(par,'Fr0',150);
g    = 9.81;

vx_min    = getd(par,'vx_min',0.3);
alpha_tol = getd(par,'alpha_tol',0.0);

alpha_min_f  = getd(par,'alpha_min_f',-0.35);
alpha_max_f  = getd(par,'alpha_max_f', 0.35);
alpha_min_r  = getd(par,'alpha_min_r',-0.35);
alpha_max_r  = getd(par,'alpha_max_r', 0.35);

% friction circle
mu        = getd(par,'mu',0.9);
mu_margin = getd(par,'mu_margin',0.85);
Fx_min    = getd(par,'Fx_min',-6000);
Fx_max    = getd(par,'Fx_max', 3000);

L        = lf + lr;
Fz_front = getd(par,'Fz_front', m*g*(lf/L));

% ----- NEW: relaxation length (front/rear), come nel 3DOF -----
wf = getd(par,'wf',1.0);   % [m] relaxation length anteriore
wr = getd(par,'wr',1.0);   % [m] relaxation length posteriore

% ----- Stati/ingressi -----
X   = x(1);
Y   = x(2);
phi = x(3);
vx  = x(4);
vy  = x(5);
om  = x(6);

FxF = u(1);
del = u(2);

% Se non arrivano gli slip rilassati precedenti, inizializza a 0
if nargin < 5 || isempty(alpha_f_sigma), alpha_f_sigma = 0; end
if nargin < 6 || isempty(alpha_r_sigma), alpha_r_sigma = 0; end

% ==============================
% ==== Slip angle istantanei ===
% ==============================
vx_safe = sign(vx) * max(abs(vx), vx_min);

alpha_f = atan2(vy + lf*om, vx_safe) - del;
alpha_r = atan2(vy - lr*om, vx_safe);

if abs(alpha_f) < alpha_tol, alpha_f = 0; end
if abs(alpha_r) < alpha_tol, alpha_r = 0; end

alpha_f = min(max(alpha_f, alpha_min_f), alpha_max_f);
alpha_r = min(max(alpha_r, alpha_min_r), alpha_max_r);

% ==============================
% ==== RELAXATION sugli slip ===
% ==============================
% Modello: dα_σ/dt = (v/w) (α - α_σ)
% con v ≈ vx_safe, come nel blocco 3DOF (wheel center speed)

v_wf = vx_safe;
v_wr = vx_safe;

alpha_f_sigma_dot  = (v_wf / wf) * (alpha_f - alpha_f_sigma);
alpha_r_sigma_dot  = (v_wr / wr) * (alpha_r - alpha_r_sigma);

alpha_f_sigma_next = alpha_f_sigma + Ts * alpha_f_sigma_dot;
alpha_r_sigma_next = alpha_r_sigma + Ts * alpha_r_sigma_dot;

% ===== Usa gli slip RILASSATI per le forze laterali =====
Ffc = -Cf * alpha_f_sigma_next;   % FRONT lateral (tyre frame, rilassato)
Frc = -Cr * alpha_r_sigma_next;   % REAR  lateral (body frame)

% ==============================
% === Friction circle front ====
% ==============================
Fx_pre = min(max(FxF, Fx_min), Fx_max);
Fy_pre = Ffc;

Ftot_max = mu * Fz_front;
Ftot = sqrt(Fx_pre^2 + Fy_pre^2);

if Ftot > Ftot_max && Ftot > 0
    scale   = Ftot_max / Ftot;
    FxF_lim = Fx_pre * scale;
    Ffc     = Fy_pre * scale;
else
    FxF_lim = Fx_pre;
end

Ffl = FxF_lim;
Frx = 0.0;

c_del = cos(del);
s_del = sin(del);

Ffx =  Ffl*c_del - Ffc*s_del;
Ffy =  Ffl*s_del + Ffc*c_del;
Fry =  Frc;

% (drag/rolling disattivati come prima)
sumFx = Ffx + Frx;
sumFy = Ffy + Fry;
Mz    = lf*Ffy - lr*Fry;

% ----- Dinamica continua -----
Xdot   = vx*cos(phi) - vy*sin(phi);
Ydot   = vx*sin(phi) + vy*cos(phi);
phidot = om;
vxdot  = sumFx/m + vy*om;
vydot  = sumFy/m - vx*om;
omdot  = Mz/Iz;

xnext = x + Ts*[Xdot; Ydot; phidot; vxdot; vydot; omdot];
end

function v = getd(s,f,d)
    if isfield(s,f), v = s.(f); else, v = d; end
end
