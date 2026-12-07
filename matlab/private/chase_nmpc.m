function [plan,diagnostic]=chase_nmpc(state,packet,now,ctx,previous)
% Direct four-wheel NMPC with move-blocked offsets to a feasible warm start.
settings=ctx.options.phase3;
model=ctx.options.nativeTire;
dt=ctx.pid.dt;
nominalContext=ctx;
nominalContext.options.method="B0";
[~,seed]=chase_rollout(state,packet,now,nominalContext,1,state.rngState);
blocks=repelem(1:numel(settings.mpcBlocks),settings.mpcBlocks);
N=numel(blocks);
assert(N==size(seed.command,1));
seed=seed.command';
unitTorque=100/ctx.options.torqueScale;
reference=zeros(4*numel(settings.mpcBlocks),1);
initial=reference;
prediction=cell(1,N);
for k=1:N
    prediction{k}=chase_forecast_leader(packet,now,k*dt,ctx);
end
if ~isempty(previous)
    shift=settings.mpcEvery;
    aligned=previous(:,min((1:N)+shift,N));
    warm=zeros(4,numel(settings.mpcBlocks));
    for j=1:size(warm,2)
        use=blocks==j & (1:N)<=N-shift;
        if any(use), warm(:,j)=mean(aligned(:,use)-seed(:,use),2)/unitTorque; end
    end
    initial=min(max(warm(:),-1.45),1.45);
end
evaluations=0;
[res0,baseOK,base]=predict(reference);
[resi,warmOK]=predict(initial);
if ~warmOK || sum(resi.^2)>sum(res0.^2)
    initial=reference;
    resi=res0;
end
persistent options iter
if isempty(options) || iter~=settings.mpcIterations
    iter=settings.mpcIterations;
    options=optimoptions('lsqnonlin','Display','off','SpecifyObjectiveGradient',true,...
        'MaxIterations',iter,'FunctionTolerance',1e-4,'OptimalityTolerance',1e-4,'StepTolerance',2e-4);
end
[z,~,~,flag,solver]=lsqnonlin(@objective,initial,-1.5*ones(size(initial)),1.5*ones(size(initial)),options);
[res,ok,full]=predict(z);
cost=sum(res.^2);
baseCost=sum(res0.^2);
accepted=ok && (~baseOK || cost<=baseCost+1e-8);
plan=base(:,:,1);
if accepted,plan=full(:,:,1);end
diagnostic=struct('accepted',accepted,'solverStatus',flag,'iterations',solver.iterations,...
    'calls',evaluations,'seedCost',baseCost,'warmCost',sum(resi.^2),'optimizedCost',cost,...
    'feasible',accepted||baseOK,'candidateFeasible',ok,'seedFeasible',baseOK,...
    'firstCommand',plan(:,1),'commandPlan',plan);

    function [error,jac]=objective(z)
        if nargout==1
            error=predict(z);
        else
            step=.003*ones(size(z));
            step(z>1.497)=-.003;
            error=predict([z,z+diag(step)]);
            jac=(error(:,2:end)-error(:,1))./step';
            error=error(:,1);
        end
    end

    function [residual,feasible,sequence]=predict(z)
        count=size(z,2);
        evaluations=evaluations+count;
        residual=zeros(16*N,count);
        feasible=true(1,count);
        sequence=zeros(4,N,count);
        x=repmat(state.x,1,count);
        tire=state.tire;
        station=repmat(state.chaseS,1,count);
        last=repmat(state.cmd,1,count);
        for n=1:N
            index=(blocks(n)-1)*4+(1:4);
            raw=seed(:,n)+unitTorque*z(index,:);
            cmd=chase_project_command(raw,last,x,ctx);
            sequence(:,n,:)=reshape(cmd,4,1,count);
            [next,tire]=carsim_tire_predict(x,tire,cmd,model,1);
            [task,valid,station]=chase_tracking_residual(next,station,prediction{n},ctx);
            if n==N,task=sqrt(1+settings.terminalWeight)*task;end
            residual((n-1)*16+(1:16),:)=[task;...
                sqrt(settings.mpcEffort)*(cmd-seed(:,n))/unitTorque;...
                sqrt(settings.mpcSlew)*(cmd-last)/(ctx.pid.commandSlew*dt)];
            feasible=feasible&valid;
            last=cmd;
            x=next;
        end
        residual=residual/sqrt(N);
    end
end
