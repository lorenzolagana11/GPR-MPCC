function [d_long, s_target, s_ego, e_c_target, e_c_ego] = spacing_along_path(p_target, p_ego, ref)
%WORLD.SPACING_ALONG_PATH  Distanza curvilinea leader-ego e errori laterali.
    [s_target, e_c_target] = world.project_point_on_reference(p_target, ref.XY, ref.s, false);
    [s_ego,  e_c_ego ] = world.project_point_on_reference(p_ego,  ref.XY, ref.s, false);
    d_long = s_target - s_ego;  % aggiungi eventuali correzioni (paraurti) qui
end

%     ref=reference_centerline = struct( ...
%         'XY',   XY_ref, ...          % [N×2]
%         's',    s_ref,  ...          % [N×1]
%         'ds',   ds,     ...          % scalare
%         'phi',  phi_ref, ...         % [N×1] heading (rad)
%         't',    t_hat,   ...         % [N×2] versore tangente
%         'n',    n_hat,   ...         % [N×2] versore normale
%         'kappa',kappa    ...         % [N×1] curvatura
%     );
%N = P.N;
