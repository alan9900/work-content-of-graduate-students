function [p,check] = build_gearbox_mesh_maps(p)
% Offline evaluation. No measured friction or temperature maps are implied.
[T,N] = ndgrid(p.torqueAxis,p.rpmAxis);
dims = [size(T),numel(p.tempAxis),2];
p.meshFraction = zeros(dims); p.meshShare = zeros(dims);
check = struct('pointsPerPath',200,'maxContactResidual_C',0,'maxIterations',0, ...
    'maxRelativeQuadratureError',0,'maxSampledInterpolationError',0);
for k = 1:2
    for j = 1:numel(p.tempAxis)
        [f,h,r,it] = gearbox_mesh_contact(p,k,T,N,p.tempAxis(j),check.pointsPerPath);
        p.meshFraction(:,:,j,k) = reshape(f,size(T));
        p.meshShare(:,:,j,k) = reshape(h,size(T));
        check.maxContactResidual_C = max(r,check.maxContactResidual_C);
        check.maxIterations = max(it,check.maxIterations);
    end
    for point = [4 180 35;42 1700 68;110 3900 72;200 6900 91]'
        x = num2cell(point);
        f200 = gearbox_mesh_contact(p,k,x{:},200);
        f400 = gearbox_mesh_contact(p,k,x{:},400);
        fMap = interpn(p.torqueAxis,p.rpmAxis,p.tempAxis,p.meshFraction(:,:,:,k),x{:});
        check.maxRelativeQuadratureError = max(check.maxRelativeQuadratureError,abs(f200/f400-1));
        check.maxSampledInterpolationError = max(check.maxSampledInterpolationError,abs(fMap/f200-1));
    end
end
assert(all(isfinite(p.meshFraction),'all') && all(p.meshFraction>0 & p.meshFraction<1,'all'));
assert(all(p.meshShare>0 & p.meshShare<1,'all'));
end
