function [dL, dR, st] = encoder_model(v_true, w_true, st, E, dt)
%% encoder_model.m - counts produced by the two rear encoders in one step
% st keeps the continuous wheel angle so that no fraction of a count is lost.
if isempty(st)
    st.angL = 0;  st.angR = 0;  st.cL = 0;  st.cR = 0;
end
vL = (v_true - w_true*E.track/2)*(1 + E.slip_std*randn);
vR = (v_true + w_true*E.track/2)*(1 + E.slip_std*randn);
st.angL = st.angL + vL*dt/(E.r_nominal*E.r_err_L);
st.angR = st.angR + vR*dt/(E.r_nominal*E.r_err_R);
cL = floor(st.angL/(2*pi)*E.cpr);
cR = floor(st.angR/(2*pi)*E.cpr);
dL = cL - st.cL;  dR = cR - st.cR;
st.cL = cL;       st.cR = cR;
end
