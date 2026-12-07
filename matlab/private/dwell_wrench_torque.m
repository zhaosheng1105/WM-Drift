function [targetCommand,state]=dwell_wrench_torque(state,ctx,vRef,courseRef,betaRef,rRef,kappa,vProgress,leadAccel,betaGradient,yawAdvance)
% Experimental wheel-slip allocation for fixed steering.
m=ctx.options.nativeTire;
b=m.vehicle;
s=b.scale;
tire=state.tire;
x=state.x;
v=hypot(x(4),x(5))*s.speed;
yawRate=x(6)/s.time;
beta=atan2(x(5),x(4));
course=x(3)+beta;
courseError=atan2(sin(courseRef-course),cos(courseRef-course));
eBeta=beta-betaRef;
c=cos(tire.steer);sn=sin(tire.steer);
vLong=x(4)*s.speed-m.yWheel*yawRate;
vLat=x(5)*s.speed+m.xWheel*yawRate;
vx=max(c.*vLong+sn.*vLat,.55);
slipAngle=(-sn.*vLong+c.*vLat)./vx;
fz=max(tire.fz,800);
kt=ctx.cfg.devWrench;
courseGain=.85;
yawGain=4.4;
switch kt
    case 8
        courseGain=1.10;
        yawGain=3.4;
    case 9
        courseGain=.75;
        yawGain=5.1;
end
vDot=min(max(1.7*(vRef*s.speed-v)+.32*leadAccel*s.speed/s.time,-2.7),2.7);
courseRate=kappa*vProgress/s.time+min(max(courseGain*courseError,-.50),.50);
wantLat=v*courseRate;
latLimit=.992*b.roadMu*9.81;
wantLat=min(max(wantLat,-latLimit),latLimit);
yawPriority=.8;
yawFF=0;
if kt>=11
    transition=min(1,abs(betaGradient)*ctx.cfg.switchHalfLength/(deg2rad(ctx.cfg.betaDegrees)*15/8));
    yawPriority=.88+(.75+0.20*(kt==12))*transition;
    yawFF=(.78+.4*(kt==13))*yawAdvance*vProgress^2/s.time^2;
end
yawAcc=yawGain*(rRef/s.time-yawRate)+.25*eBeta+yawFF;
yawAcc=min(max(yawAcc,-2.8),2.8);
desired=[vDot; wantLat; yawAcc];
rot=[cos(beta) sin(beta); -sin(beta) cos(beta)];
roll=min(max(tire.rollingMoment,-15),15);
drag=b.rollingCoefficient*b.mass_kg*9.81+b.aeroDrag_Npmps2*x(4)*s.speed*abs(x(4)*s.speed);
lower=-.94*ones(4,1);
upper=2.25*ones(4,1);
if ~isfield(state,'dwellSlip')
    state.dwellSlip=min(max(tire.kappaInstant,lower),upper);
    state.dwellCount=0;
end
previous=state.dwellSlip;
decay=min(1,state.dwellCount/10);
fxBias=decay*min(max(tire.fxOffset,-380),380);
fyBias=decay*min(max(tire.fyOffset,-500),500);
nominal=previous;
opts=optimoptions('lsqnonlin','Display','off','MaxIterations',9,...
                  'FunctionTolerance',1e-4,'StepTolerance',2e-3);
[z,score]=lsqnonlin(@residual,nominal,lower,upper,opts);
if score>.5 && (state.dwellCount<5 || mod(state.dwellCount,10)==0)
    starts=[.75 .75 -.45 -.45;-.50 -.50 .60 .60;.5 -.45 -.40 .55;...
            -.45 .5 .55 -.40;0 0 0 0]';
    for j=1:size(starts,2)
        [candidate,test]=lsqnonlin(@residual,starts(:,j),lower,upper,opts);
        if test<score
            score=test;
            z=candidate;
        end
    end
end
state.dwellSlip=z;
state.dwellCount=state.dwellCount+1;
[~,motor]=evaluate(z);
omegaGoal=vx.*(1+z)./tire.radius;
omegaError=min(max(omegaGoal-tire.omega,-22),22);
wheelCommand=motor+8.0*omegaError;
if kt==14
    switching=min(1,abs(betaGradient)*ctx.cfg.switchHalfLength/(deg2rad(ctx.cfg.betaDegrees)*15/8));
    lowSideslip=max(0,min(1,1-abs(beta)/deg2rad(20)));
    extraMoment=min(max(265*(rRef/s.time-yawRate),-200),200)*sqrt(switching)*lowSideslip;
    wheelCommand=wheelCommand+extraMoment*[-.7;.7;-1.3;1.3];
end
targetCommand=wheelCommand/s.torque;

    function e=residual(z)
        [a,motor,cap]=evaluate(z);
        excess=max(abs(motor)-cap,0);
        e=[(a-desired).*[1;1.15;yawPriority]; .10*(z-previous); excess/120];
    end

    function [through,motor,cap]=evaluate(z)
        [fx,fy]=carsim_tire_force_map(z,slipAngle,fz,m);
        fx=fx+fxBias; fy=fy+fyBias;
        fxBody=c.*fx-sn.*fy;
        fyBody=sn.*fx+c.*fy;
        moment=sum(m.xWheel.*fyBody-m.yWheel.*fxBody+tire.mz);
        acc=rot*[sum(fxBody)-drag;sum(fyBody)]/b.mass_kg;
        through=[acc; moment/b.yawInertia_kgm2];
        motor=tire.radius.*fx-roll;
        rpm=vx.*(1+z)./tire.radius*(30/pi);
        cap=interp1(b.motorCurve(:,1),b.motorCurve(:,2),min(rpm,b.motorCurve(end,1)));
    end
end
