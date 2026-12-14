function verify_offline(runSimulation)
%VERIFY_OFFLINE Check report replay, then optionally simulate the letter R.
% Run from the repository root. Pass false for the data-only check.
if nargin == 0
    runSimulation = true;
end
root = fileparts(mfilename('fullpath'));
assert(strcmpi(which('setup'),fullfile(root,'setup.m')), ...
    'Run verify_offline from the repository root.');
setup();
summary = reproduce_tracking();
report=[1.499 2.635 2.247 .969 1.143 .496 1.111 .444 .808
2.108 3.969 3.329 1.447 1.533 .692 1.606 .683 1.765
1.195 2.021 1.720 .796 .891 .390 .840 .369 .639
1.560 3.159 2.543 1.070 1.135 .514 1.216 .506 1.358
.582 1.358 .888 .425 .398 .178 .467 .204 .487
.133 .649 .250 .097 .091 .041 .232 .044 .273
.243 1.224 .495 .173 .170 .076 .439 .079 .332];
assert(isequal(round(summary{:,4:12},3),report))
fprintf('Matched 63 report values to three decimals.\n');
if ~runSimulation
    return
end
cfg = pantograph_default_config();
ref = slx_prepare_reference_tables(cfg);
assert(size(ref.q,1)==9238 && all(isfinite(ref.q),'all'));
res = pantograph_run_simulation(cfg);
s = res.sim;
flags = s.mpcExitflag(s.mpcDidSolve);
assert(numel(flags)==1848 && all(flags>0),'Unexpected QP count or failure.');
assert(all(isfinite([s.qAct s.V res.met.cartErrNorm]),'all'));
assert(max(res.met.cartReconErr)<1e-10,'Forward kinematics mismatch.');
rmsMM = 1000*sqrt(mean(res.met.cartErrNorm.^2));
% Regression baseline from R2025b, independent of the measured report.
assert(abs(rmsMM-1.42518768)<1e-4,'Unexpected simulated RMS %.9g mm.',rmsMM);
fprintf('Letter R simulation passed with %d solves and %.6f mm RMS.\n',numel(flags),rmsMM);
end
