function verify_joint_feedback()
%VERIFY_JOINT_FEEDBACK Check the joint command hypothesis against recorded data.
% Run setup first. Uses Control System Toolbox and no Simulink models.
root = fileparts(fileparts(mfilename('fullpath')));
% The following runs controller design scripts only. No model is loaded.
[A,B,L,kp,kv,ki]=jointGains();
fprintf('LQI gains %.12f %.12f %.12f\n',kp,kv,ki);
[kp0,kv0]=baseline();
[s,~]=reproduce_tracking();
m=readtable(fullfile(root,'data','tracking','trials.csv'),'Delimiter',',','TextType','string');
for i=1:4
    % The two voltage channels have opposite polarity to the observer input.
    rec=load(fullfile(root,'data','tracking',m.File(i)),'data'); d=rec.data;
    for j=[0 4]
        u=-d(2+j,:); ref=deg2rad(d(3+j,:)); y=deg2rad(d(4+j,:));
        x=zeros(2,numel(u));
        for k=1:numel(u)-1
            x(:,k+1)=A*x(:,k)+B*u(k)+L*(y(k)-x(1,k));
        end
        e=ref-x(1,:);
        if i<=2, gains=[kp0;kv0]; extra=0; else, gains=[kp;kv]; extra=ki; end
        assert(max(abs(d(14+j:17+j,:)-[gains;L]),[],'all')<1e-8);
        residual=u-gains(1)*e+gains(2)*x(2,:);
        test=residual-extra*e;
        % Report the complete result and the result after initialization.
        idx=d(1,:)>=1;
        keep = (s.ReportTable(i)~=6) | idx;
        assert(max(abs(test(keep)))<1e-8 && max(abs(x(2,keep)-d(5+j,keep)))<1e-8);
        fprintf('Table %d axis %d max rate error %.4g, logged gains only max %.4g, effective max %.4g, effective after 1s %.4g, speed after 1s %.4g\n',s.ReportTable(i),j/4,max(abs(x(2,:)-d(5+j,:))),max(abs(residual)),max(abs(test)),max(abs(test(idx))),max(abs(x(2,idx)-d(5+j,idx))));
    end
end
end
function [A,B,L,kp,kv,ki]=jointGains()
LQI_CONFIG
A=Ad; B=Bd; L=Ld; kp=k_theta_0; kv=k_omega_0; ki=k_int_0;
end
function [kp,kv]=baseline()
LQG_CONFIG
kp=k1; kv=k2;
end
