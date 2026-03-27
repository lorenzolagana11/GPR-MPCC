function traj = world_ref_to_traj(ref)
% Converte reference_centerline (world) in traj (MPCC-style) con pp e derivate.
% ref deve avere: ref.s [Nx1] crescente, ref.XY [Nx2]

s = ref.s(:);
x = ref.XY(:,1);
y = ref.XY(:,2);

% pp cubic (order 4) come nello screenshot
traj.ppx = pchip(s, x);
traj.ppy = pchip(s, y);

% derivate (pp)
traj.dppx  = fnder(traj.ppx, 1);
traj.dppy  = fnder(traj.ppy, 1);
traj.ddppx = fnder(traj.dppx, 1);
traj.ddppy = fnder(traj.dppy, 1);

% opzionale: se nel loro codice si aspettano anche questi
traj.s_max = s(end);
end
