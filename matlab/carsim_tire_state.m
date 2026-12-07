function tire=carsim_tire_state(observed,names)
% Convert the measured VS exports to SI. Row order is FL, FR, RL, RR.
cs=["L1","R1","L2","R2"];
drive=["D1_L","D1_R","D2_L","D2_R"];
tire.omega=get("AVy_"+cs)*pi/30;
tire.motorOmega=get("AV_Mt_"+drive)*pi/30;
tire.kappa=get("KappL_"+cs);
tire.tanAlpha=tand(get("AlphL_"+cs));
tire.kappaInstant=get("Kappa_"+cs);
tire.tanAlphaInstant=tand(get("Alpha_"+cs));
tire.radius=get("RRE_"+cs)/1000;
tire.steer=deg2rad(get("Steer_"+cs));
tire.fx=get("Fx_"+cs);
tire.fy=get("Fy_"+cs);
tire.fz=get("Fz_"+cs);
tire.my=get("My_WC_"+cs);
tire.mz=get("Mz_"+cs);
tire.motor=get("M_Mtr_"+drive);
    function value=get(keys)
        [found,indices]=ismember(keys,string(names));
        assert(all(found),'Missing native tire signal.');
        value=observed(:,indices)';
    end
end
