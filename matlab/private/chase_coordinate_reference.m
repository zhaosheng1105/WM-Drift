function [decision,selectedTrace,screened]=chase_coordinate_reference(state,packet,now,ctx,randomState)
timer=tic;
values=unique([ctx.options.candidates,1,state.lambda]);
screened=false;
if ctx.options.method=="P_next" && isfield(ctx.options.phase3,'referenceScreen') && ctx.options.phase3.referenceScreen
 [quiet,direction]=chase_screen_reference(state,packet,now,ctx);
 if quiet
  decision=struct('lambda',1,'fallback',false,'feasible',true,'evaluated',0,...
   'cost',NaN,'noFeasible',false,'timeout',false);
  screened=true;
  selectedTrace=[];
  return;
 end
 if direction~=0,values=values(values==1 | sign(values-1)==direction);end
end
cost=inf(size(values));valid=false(size(values));traces=cell(size(values));
nominal=find(values==1,1);order=[nominal,setdiff(1:numel(values),nominal,'stable')];
timeout=false;evaluated=0;
for j=order
 [a,traces{j}]=chase_rollout(state,packet,now,ctx,values(j),randomState);
 cost(j)=a.cost;valid(j)=a.feasible;
 evaluated=evaluated+1;
 if ctx.options.deadlinePolicy=="reject" && toc(timer)>ctx.pid.dt*ctx.options.physicalTimeScale
  timeout=true;break;
 end
end
fallback=~any(valid)||timeout;
if fallback
 index=nominal;
 if ~valid(index)
  previous=find(values==state.lambda,1);
  if valid(previous),index=previous;end
 end
else
 score=cost;score(~valid)=Inf;
 % deterministic, nominal-first tie breaking independent of evaluation order
 score=score+1e-10*abs(values-1);[~,index]=min(score);
 if ctx.options.method=="P_next" && valid(nominal) && ...
         cost(nominal)-cost(index)<ctx.options.phase3.minimumGain
  index=nominal;
 end
end
decision=struct('lambda',values(index),'fallback',fallback,'feasible',valid(index),...
 'evaluated',evaluated,'cost',cost(index),'noFeasible',~valid(index),'timeout',timeout);
selectedTrace=traces{index};selectedTrace.candidateValues=values;
selectedTrace.candidateCosts=cost;selectedTrace.candidateFeasible=valid;
selectedTrace.nominalTrace=traces{nominal};
end
