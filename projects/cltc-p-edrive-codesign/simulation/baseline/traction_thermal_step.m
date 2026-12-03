function next = traction_thermal_step(T,losses,rpm,C,edges,G0,coeff,speed,ambient,dt,share)
%TRACTION_THERMAL_STEP Backward Euler update with speed-dependent convection.
% T is in degC, losses are [copper; stator iron; rotor iron] in watts.
Q = zeros(7,1);
Q(2) = losses(1);
Q(1) = share(1)*losses(2);
Q(3) = share(2)*losses(2);
Q(4) = share(3)*losses(2);
Q(6) = losses(3);

massRate = C/dt;
matrix = diag(massRate);
rhs = massRate.*T + Q;
G = G0.*(1 + coeff.*(max(0,rpm)/speed(1))^speed(2));
for e = 1:size(edges,1)
    a = edges(e,1);
    b = edges(e,2);
    matrix(a,a) = matrix(a,a) + G(e);
    if b == 0
        rhs(a) = rhs(a) + G(e)*ambient;
    else
        matrix(b,b) = matrix(b,b) + G(e);
        matrix(a,b) = matrix(a,b) - G(e);
        matrix(b,a) = matrix(b,a) - G(e);
    end
end
next = matrix\rhs;
end
