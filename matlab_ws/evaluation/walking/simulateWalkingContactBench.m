function [latency, falsePositives, accuracy] = simulateWalkingContactBench()
%SIMULATEWALKINGCONTACTBENCH Contact fusion latency/accuracy bench.
%   Runs the probabilistic contact fusion over a crawl walking cycle with
%   noisy load measurements and measures touchdown detection latency, false
%   positives, and classification accuracy. Shared by walkingEstimatorTest
%   and the Stage-2 validation evidence export (issue #49).

% Run contact fusion over a walking cycle and measure detection latency.
cpState = initContactProbability();
gp = tachikomaGaitParams('crawl');
sched = initGaitScheduler(gp);
rng(42);
dt = 0.001;
steps = 3000;
contactTrue = false(steps, 4);
contactEst = false(steps, 4);
for k = 1:steps
    [sched, schedOut] = updateGaitScheduler(sched, dt);
    contactTrue(k, :) = schedOut.scheduledContact.';
    load = zeros(4, 1);
    for leg = 1:4
        if schedOut.scheduledContact(leg)
            load(leg) = 15.0 + 0.5 * randn;
        else
            load(leg) = 0.3 * rand + 0.1 * randn;
        end
        load(leg) = max(load(leg), 0.0);
    end
    meas = struct('footNormalForce', load);
    gaitInfo = struct('scheduledContact', schedOut.scheduledContact, ...
        'swingProgress', schedOut.swingProgress, 'timeToSwingEnd', schedOut.timeToSwingEnd);
    [cpState, out] = updateContactProbability(cpState, meas, gaitInfo, dt);
    contactEst(k, :) = out.contact.';
end

accuracy = mean(sum(contactTrue == contactEst, 1) / steps);
latencies = [];
falsePositives = 0;
for leg = 1:4
    trueDown = find(diff(double(contactTrue(:, leg))) == 1);
    estDown = find(diff(double(contactEst(:, leg))) == 1);
    for i = 1:numel(trueDown)
        td = trueDown(i);
        later = estDown(estDown >= td & estDown < td + 100);
        if ~isempty(later)
            latencies(end+1) = (later(1) - td) * dt * 1000; %#ok<AGROW>
        end
    end
    for i = 1:numel(estDown)
        ed = estDown(i);
        if ~any(abs(trueDown - ed) < 50)
            falsePositives = falsePositives + 1;
        end
    end
end
latency = struct('mean', mean(latencies), 'max', max(latencies), 'count', numel(latencies));
end
