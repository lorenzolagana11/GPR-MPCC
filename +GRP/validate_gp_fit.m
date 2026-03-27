function validate_gp_fit(GP, DS)
% VALIDATE_GP_FIT
% Valida il fit del GP sul test set:
% - calcola residui (pred - true) normalizzati e in unità fisiche;
% - plotta istogrammi dei residui;
% - calcola RMSE / NRMSE;
% - calcola NIS medio, se disponibili le varianze predette;
% - plotta residui nel tempo sul test set.

out_pred = GRP.gp_predict_three(GP, DS.Zs_te);

% residui in unità fisiche (non normalizzate)
mean_res_not_norm = out_pred.mu_not_norm - DS.Ys_te_not_norm;
cov_res_not_norm  = out_pred.s2_not_norm;

% residui nello spazio normalizzato (z-score training)
mean_res_norm = out_pred.mu_norm - DS.Ys_te;  
cov_res_norm  = out_pred.s2_norm; 

%% === ISTOGRAMMI RESIDUI ===
figure;  

subplot(2,3,1); 
histogram(mean_res_norm(:,1)); 
title('Res. NORMALIZZATI \Delta v_x (test)');

subplot(2,3,2); 
histogram(mean_res_norm(:,2)); 
title('Res. NORMALIZZATI \Delta v_y (test)');

subplot(2,3,3); 
histogram(mean_res_norm(:,3)); 
title('Res. NORMALIZZATI \Delta \omega (test)');

subplot(2,3,4); 
histogram(mean_res_not_norm(:,1)); 
title('Res. FISICI \Delta v_x (test) [non norm]');

subplot(2,3,5); 
histogram(mean_res_not_norm(:,2)); 
title('Res. FISICI \Delta v_y (test) [non norm]');

subplot(2,3,6); 
histogram(mean_res_not_norm(:,3)); 
title('Res. FISICI \Delta \omega (test) [non norm]');

%% === RMSE / NRMSE ===
rmse_test_nom = sqrt(mean((out_pred.mu_norm - DS.Ys_te).^2,1));
disp(['RMSE test (spazio normalizzato): ', mat2str(rmse_test_nom,4)]);

rmse_phys = sqrt(mean(mean_res_not_norm.^2,1));
disp(['RMSE test (unità fisiche): ', mat2str(rmse_phys,4)]);

% Normalizzazione rispetto al range del residuo di training (unità fisiche)
y_tr   = DS.Ys_tr_not_norm;
rangeY = max(y_tr,[],1) - min(y_tr,[],1);
nrmse_range = rmse_phys ./ rangeY;

fprintf('Range residui training dvx = %4f\n', rangeY(1));
fprintf('Range residui training dvy = %4f\n', rangeY(2));
fprintf('Range residui training domega = %4f\n', rangeY(3));
fprintf('NRMSE rispetto al range training = [%g, %g, %g]\n', nrmse_range);

%% === NIS (se hai la varianza in unità fisiche) ===
if isfield(out_pred,'s2_not_norm')
    NIS_comp = mean( (mean_res_not_norm.^2) ./ cov_res_not_norm, 1 );  
    fprintf('NIS medio per componente [vx, vy, omega] = [%g, %g, %g]\n', NIS_comp);
end

%% === RESIDUI SU TEST SET (SERIE TEMPORALI) ===
figure;

subplot(3,1,1);
plot(mean_res_norm(:,1)); 
hold on; 
yline(0,'--');
plot(mean_res_not_norm(:,1));
grid on;
title('ResiduI test \Delta v_x: normalizzati vs fisici');
legend('residuo norm (mu\_norm - Ys\_te)', ...
       'residuo fisico (mu\_phys - Ys\_te\_not\_norm)');

subplot(3,1,2);
plot(mean_res_norm(:,2)); 
hold on; 
yline(0,'--');
plot(mean_res_not_norm(:,2));
grid on;
title('Residui test \Delta v_y: normalizzati vs fisici');
legend('residuo norm (mu\_norm - Ys\_te)', ...
       'residuo fisico (mu\_phys - Ys\_te\_not\_norm)');

subplot(3,1,3);
plot(mean_res_norm(:,3)); 
hold on; 
yline(0,'--');
plot(mean_res_not_norm(:,3));
grid on;
title('Residui test \Delta \omega: normalizzati vs fisici');
legend('residuo norm (mu\_norm - Ys\_te)', ...
       'residuo fisico (mu\_phys - Ys\_te\_not\_norm)');

end
