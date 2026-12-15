%% run_tests.m - many noisy runs, to check the design is not lucky
o = struct('animate', false, 'plots', false);
N = 20;
for task = 1:2
    ok = 0;  clr = inf;  rmsY = 0;  out = 0;
    for seed = 1:N
        o.seed = seed;
        R = run_autonomous(task, o);
        if task == 1, pass = R.finalX > 9 && R.outside == 0;
        else,         pass = R.finalX > 9 && R.minClear > 0; end
        ok = ok + pass;  clr = min(clr, R.minClear);
        rmsY = max(rmsY, R.rmsY);  out = max(out, R.outside);
    end
    fprintf('\n=== Task %d: %d/%d runs passed | worst RMS Y %.1f mm', task, ok, N, 1000*rmsY);
    if task == 2, fprintf(' | worst clearance %.0f mm ===\n', 1000*clr);
    else,         fprintf(' | worst lane excursion %.0f mm ===\n', 1000*out); end
end
