function [x,tire]=carsim_tire_predict(x,tire,command,model,steps)
% Advance an independent copy of the measured or predicted tire state.
% Columns are independent constant-command trajectories. The command and
% body state conform to the controller's similarity units. Tires use SI.
s=model.vehicle.scale;
x=x+zeros(6,size(command,2));
y=[x(1:2,:)*s.length;x(3,:);x(4:5,:)*s.speed;x(6,:)/s.time];
z=[tire.omega;tire.kappa;tire.tanAlpha;tire.motor]+zeros(16,size(command,2));
command=command*s.torque;
c=cos(tire.steer); sn=sin(tire.steer);
b=model.vehicle;
% Midpoint substeps resolve wheel spin and tire-state coupling.
substeps=4;
h=model.dt/substeps;
for k=1:steps*substeps
    t=tire.elapsed+(k-1)*h;
    [dy,dz]=derivative(y,z,t);
    ym=y+h/2*dy;
    zm=z+h/2*dz;
    zm=releaseSlip(ym,zm);
    [dy,dz]=derivative(ym,zm,t+h/2);
    y=y+h*dy;
    z=releaseSlip(y,z+h*dz);
end
x=[y(1:2,:)/s.length;y(3,:);y(4:5,:)/s.speed;y(6,:)*s.time];
if nargout>1
    tire.omega=z(1:4,:);
    tire.kappa=z(5:8,:);
    tire.tanAlpha=z(9:12,:);
    tire.motor=z(13:16,:);
    tire.elapsed=tire.elapsed+model.dt*steps;
    [~,~,tire.fx,tire.fy]=derivative(y,z,tire.elapsed);
end

    function [dy,dz,fx,fy]=derivative(y,z,t)
        u=y(4,:); v=y(5,:); r=y(6,:);
        omega=z(1:4,:); kappa=z(5:8,:); alpha=z(9:12,:); motor=z(13:16,:);
        [vx,vy]=contact(y);
        denom=max(vx,2/3.6);
        instant=tire.radius.*omega./denom-1;
        [fx,fy]=carsim_tire_force_map(kappa,alpha,tire.fz,model);
        residualDecay=exp(-t/.35);
        fx=fx+residualDecay*tire.fxOffset;
        fy=fy+residualDecay*tire.fyOffset;
        fxBody=c.*fx-sn.*fy; fyBody=sn.*fx+c.*fy;
        fxSum=sum(fxBody,1); fySum=sum(fyBody,1);
        moment=sum(model.xWheel.*fyBody-model.yWheel.*fxBody+tire.mz,1);
        dy=[cos(y(3,:)).*u-sin(y(3,:)).*v;sin(y(3,:)).*u+cos(y(3,:)).*v;r;...
            fxSum/b.mass_kg+r.*v-b.aeroDrag_Npmps2*u.*abs(u)/b.mass_kg;...
            fySum/b.mass_kg-r.*u;moment/b.yawInertia_kgm2];
        cap=motorCap(omega,model);
        requested=min(max(command,-cap),cap);
        dz=[(motor-tire.radius.*fx+tire.rollingMoment)/model.wheelInertia;...
            denom.*(instant-kappa)/model.relaxation(1);...
            denom.*(vy./denom-alpha)/model.relaxation(2);...
            (requested-motor)/model.motorTau];
    end

    function [vx,vy]=contact(y)
        uc=y(4,:)-model.yWheel*y(6,:);
        vc=y(5,:)+model.xWheel*y(6,:);
        vx=c.*uc+sn.*vc+tire.offsetX;
        vy=-sn.*uc+c.*vc+tire.offsetY;
    end

    function z=releaseSlip(y,z)
        vx=contact(y);
        instant=tire.radius.*z(1:4,:)./max(vx,2/3.6)-1;
        kappa=z(5:8,:);
        % OPT_TIRE_LAG_KAPPA=2. Release lag when slip returns towards zero.
        release=abs(instant)<abs(kappa) | instant.*kappa<0;
        kappa(release)=instant(release);
        z(5:8,:)=kappa;
    end
end

function bound=motorCap(omega,model)
table=model.vehicle.motorCurve;
rpm=abs(omega)*(30/pi);
q=min(rpm/table(2,1),size(table,1)-2);
i=min(floor(q)+1,size(table,1)-1);
last=rpm>=table(end-1,1);
i(last)=size(table,1)-1;
x0=reshape(table(i(:),1),size(i)); x1=reshape(table(i(:)+1,1),size(i));
y0=reshape(table(i(:),2),size(i)); y1=reshape(table(i(:)+1,2),size(i));
f=min(max((rpm-x0)./(x1-x0),0),1);
bound=y0+f.*(y1-y0);
end
