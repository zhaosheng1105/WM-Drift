function [fx,fy]=carsim_tire_force_map(kappa,tanAlpha,fz,model)
% Table of normalized combined-slip forces fitted from CarSim tire outputs.
rho=sqrt(kappa.^2+tanAlpha.^2+1e-12);
s=min(asinh(rho/.03)*model.slipScale,model.nSlip-1-1e-9);
q=min((kappa./rho).^2*(model.nAngle-1),model.nAngle-1-1e-9);
i=floor(s); j=floor(q);
f=s-i; g=q-j;
index=1+i+model.nSlip*j;
load=min(max((fz-3200)/2000,-1.25),1.25);
fx=fz.*(kappa./rho).*lookup(model.mapX);
fy=-fz.*(tanAlpha./rho).*lookup(model.mapY);
if isfield(model,'devGripScale')
    fx=fx*model.devGripScale;
    fy=fy*model.devGripScale;
end
    function result=lookup(grid)
        value=lookupPlane(grid(:,:,1));
        gradient=lookupPlane(grid(:,:,2));
        result=min(max(value+load.*gradient,0),.50);
    end
    function value=lookupPlane(grid)
        value=(1-f).*((1-g).*grid(index)+g.*grid(index+model.nSlip))+ ...
            f.*((1-g).*grid(index+1)+g.*grid(index+model.nSlip+1));
    end
end
