function u=wm_box_reference(J,reg,e,lim)
% Minimize ||e+Ju||^2 + u'*diag(reg)*u over a two-dimensional box.
Q=J'*J+diag(reg);g=J'*e; u=-Q\g;
if all(abs(u)<=lim),return;end
candidates=zeros(2,4);
for i=1:2
 j=3-i;idx=(i-1)*2+(1:2);candidates(i,idx)=[-lim(i),lim(i)];
 candidates(j,idx)=min(max(-(g(j)+Q(j,i)*candidates(i,idx))/Q(j,j),-lim(j)),lim(j));
end
[~,k]=min(sum((e+J*candidates).^2,1)+sum(reg.*candidates.^2,1));u=candidates(:,k);
end
