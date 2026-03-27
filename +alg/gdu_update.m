function state = gdu_update(missed, P)
if missed >= P.GDU.poor_missed
    state = 'ACC';
elseif missed >= P.GDU.fair_missed
    state = 'CACC';
else
    state = 'PLATOON';
end
end
