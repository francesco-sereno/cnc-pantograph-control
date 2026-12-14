function [summary,trials] = reproduce_tracking()
%REPRODUCE_TRACKING Evaluate the full records underlying report Tables 4 to 10.
% Run setup first. Output positions are in mm and joint errors in degrees.
% No model, G-code input, path resampling or controller execution is required.
root = fileparts(fileparts(mfilename('fullpath')));
manifest = readtable(fullfile(root,'data','tracking','trials.csv'), ...
    'Delimiter',',','ReadVariableNames',true,'TextType','string');
assert(isequal(manifest.ReportTable,(4:10)'), 'Unexpected trial order or missing record.');
N = height(manifest);
values = zeros(N,11);
trials = struct([]);
for k = 1:N
    file = fullfile(root,'data','tracking',manifest.File(k));
    checkHash(file,manifest.SHA256(k));
    record = load(file,'data');
    x = record.data;
    assert(isa(x,'double') && isequal(size(x),[manifest.Rows(k),manifest.Samples(k)]) ...
        && all(isfinite(x(:))), 'Unexpected data layout in %s', file);
    t = x(1,:);
    assert(t(1)==0 && all(abs(diff(t)-0.002)<1e-10), 'Invalid clock in %s',file);

    % The two log layouts share rows 1 to 13. Validate the angle convention
    % independently before using the logged Cartesian signals for the metric.
    target = 10*x(10:11,:);
    measured = 10*x(12:13,:);
    reconstructed = upperBranch(x(4,:),x(8,:));
    assert(max(abs(reconstructed(:)-measured(:)))<1e-8, 'FK mismatch in %s', file);
    e = target-measured;
    magnitude = hypot(e(1,:),e(2,:));
    joint = x([3 7],:)-x([4 8],:);
    last = find(any(diff(target,1,2)~=0,1),1,'last')+1;
    assert(~isempty(last),'No motion in %s',file);
    % Midpoint plotting positions match the original prctile definition.
    p95 = interp1(((1:numel(t))-0.5)/numel(t),sort(magnitude),0.95);
    values(k,:) = [sqrt(mean(magnitude.^2)),max(magnitude),p95, ...
        sqrt(mean(e.^2,2))',sqrt(mean(joint(1,:).^2)),max(abs(joint(1,:))), ...
        sqrt(mean(joint(2,:).^2)),max(abs(joint(2,:))),t(last),t(end)-t(last)];
    trials(k).time_s = t;
    trials(k).reference_mm = target;
    trials(k).measured_mm = measured;
    trials(k).error_mm = magnitude;
    trials(k).voltage_V = x([2 6],:);
end
names = {'RMS_mm','Peak_mm','P95_mm','RMS_X_mm','RMS_Y_mm', ...
    'RMS_A_deg','Peak_A_deg','RMS_B_deg','Peak_B_deg','LastChange_s','Hold_s'};
summary = [manifest(:,{'ReportTable','Controller','Trajectory'}), ...
    array2table(values,'VariableNames',names)];
if nargout==0
    disp(summary);
end
end

function E = upperBranch(a,b)
% Intersection of equal-radius circles for the logged assembly mode.
L = 127;
C = L*[cosd(a);sind(a)];
D = L*[2-sind(b);cosd(b)];
d = D-C;
d2 = sum(d.^2,1);
assert(all(d2>0 & d2<=4*L^2),'Invalid linkage configuration.');
E = (C+D)/2 + [-d(2,:);d(1,:)].*sqrt(L^2./d2-0.25);
end

function checkHash(file,expected)
assert(usejava('jvm'),'The SHA-256 check requires MATLAB with its JVM enabled.');
fid = fopen(file,'rb');
assert(fid>=0,'Missing recording: %s',file);
cleanup = onCleanup(@() fclose(fid));
md = java.security.MessageDigest.getInstance('SHA-256');
md.update(fread(fid,Inf,'*int8'));
digest = lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[]));
assert(strcmp(digest,expected),'Recording differs from the selected report file: %s',file);
end
