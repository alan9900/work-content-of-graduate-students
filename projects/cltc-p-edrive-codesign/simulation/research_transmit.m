function g = research_transmit(a,w,T)
% Balance the signed wheel demand with positive motor torque and friction brake.
oil = T(a.n+10);
if ~a.c.dynamicOil, oil = a.c.referenceOil_C; end
ideal = w(2)/a.ratio;
torque = max(0,ideal);
for k = 1:12
    drag = reshape(a.g.drag(torque,w(1),oil),[],1);
    updated = max(0,ideal+sum(drag(1:4)));
    residual = abs(updated-torque);
    if residual<1e-9, break; end
    torque = updated;
end
assert(isfinite(updated) && residual<1e-8,'Unresolved gearbox operating point.');
omega = w(3)*pi/30;
brake = max(0,(torque-sum(drag(1:4))-ideal)*omega);
g = [torque;drag(1:4)*omega;drag(5:end)*omega;brake];
end
