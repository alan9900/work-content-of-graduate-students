function [nu_cSt,rho] = gearbox_viscosity(T,p)
% Two-temperature Walther interpolation; density uses an assumed expansion coefficient.
nu_cSt = 10.^(10.^(p.waltherA-p.waltherB.*log10(T+273.15)))-0.7;
rho = p.rho20./(1+p.expansion.*(T-20));
end
