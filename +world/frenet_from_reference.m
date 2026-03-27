function [phi_ref, t_hat, n_hat, kappa] = frenet_from_reference(XY_ref, s_ref)
%WORLD.FRENET_FROM_REFERENCE  Heading, tangente, normale, curvatura lungo s.
    Xr = XY_ref(:,1); Yr = XY_ref(:,2);
    dx   = gradient(Xr, s_ref);   dy   = gradient(Yr, s_ref);
    d2x  = gradient(dx, s_ref);   d2y  = gradient(dy, s_ref);

    phi_ref = atan2(dy, dx);
    t_hat   = [cos(phi_ref), sin(phi_ref)];
    n_hat   = [sin(phi_ref), -cos(phi_ref)]; %normale a dx

    denom = max((dx.^2 + dy.^2).^(3/2), 1e-12);
    kappa = (dx .* d2y - dy .* d2x) ./ denom;

    % opzionale: riempi eventuali buchi ai bordi
    phi_ref = fillmissing(phi_ref,'nearest');
    kappa   = fillmissing(kappa,'nearest');
end
