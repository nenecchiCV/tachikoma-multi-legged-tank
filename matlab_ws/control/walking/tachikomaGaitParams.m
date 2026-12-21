function gait = tachikomaGaitParams(name, overrides)
%TACHIKOMAGAITPARAMS Phase-based gait parameters for crawl, trot, and stand.
%   Gaits are parameterized by duty factor, cycle period, and per-leg phase
%   offsets so that crawl and trot share one scheduling frame (W-05). Leg
%   order is FL=1, FR=2, RL=3, RR=4. Leg phase phi in [0,1) advances at
%   1/cyclePeriod; the leg is in stance while phi < dutyFactor and in swing
%   while phi >= dutyFactor. Larger phase offsets therefore swing earlier.
%
%   Crawl uses the lateral sequence RL -> FL -> RR -> FR spaced a quarter
%   cycle apart, so only one leg swings at a time for duty >= 0.75. Trot uses
%   diagonal pairs (FL,RR) and (FR,RL) at duty 0.5.

if nargin < 1 || isempty(name)
    name = 'crawl';
end
if nargin < 2 || isempty(overrides)
    overrides = struct();
end

gait = struct();
gait.name = string(name);
switch lower(char(gait.name))
    case 'stand'
        gait.dutyFactor = 1.0;
        gait.cyclePeriod = 1.0;
        gait.phaseOffsets = zeros(4, 1);
        gait.stepHeight = 0.0;
        gait.strideLength = 0.0;
        gait.swingSequence = zeros(0, 1);
    case 'crawl'
        % Duty 0.875: the all-stance overlap (duty - 0.75 of the cycle per
        % transition) is the only time the body can cross the diagonal edge
        % shared by consecutive support triangles in the lateral sequence.
        % Kinematic replay shows quasi-static margins stay positive at
        % 0.05-0.15 m/s only with this much overlap (W-05 parameter study).
        gait.dutyFactor = 0.875;
        gait.cyclePeriod = 1.0;
        % Lateral sequence RL(3) -> FL(1) -> RR(4) -> FR(2): the largest
        % offset swings first, spaced one quarter cycle apart.
        gait.phaseOffsets = [0.50; 0.00; 0.75; 0.25];
        gait.stepHeight = 0.04;
        gait.strideLength = 0.06;
        gait.swingSequence = [3; 1; 4; 2];
    case 'trot'
        gait.dutyFactor = 0.50;
        gait.cyclePeriod = 0.4;
        gait.phaseOffsets = [0.5; 0.0; 0.0; 0.5];
        gait.stepHeight = 0.04;
        gait.strideLength = 0.06;
        gait.swingSequence = [1; 4; 2; 3];
    otherwise
        error('tachikomaGaitParams:unknownGait', 'Unknown gait "%s".', gait.name);
end
gait.velocityFeedbackGain = 0.5 * gait.cyclePeriod;
gait.yawRateFeedbackGain = 0.5 * gait.cyclePeriod;

fields = fieldnames(overrides);
for k = 1:numel(fields)
    if ~isfield(gait, fields{k})
        error('tachikomaGaitParams:unknownOverride', ...
            'No gait parameter "%s" to override.', fields{k});
    end
    gait.(fields{k}) = overrides.(fields{k});
end

validateattributes(gait.dutyFactor, {'double'}, {'scalar', '>', 0.0, '<=', 1.0});
validateattributes(gait.cyclePeriod, {'double'}, {'scalar', 'positive'});
validateattributes(gait.phaseOffsets, {'double'}, {'size', [4, 1]});
if gait.dutyFactor >= 0.75 && gait.dutyFactor < 1.0
    % With duty >= 0.75 at most one leg is allowed to swing at a time. Swing
    % starts are spaced circularly like the offsets themselves (start_i =
    % mod(duty - offset_i, 1), an invertible shift of the offsets), so
    % non-overlap of equal-width swing windows reduces to offset separation.
    swingWidth = 1 - gait.dutyFactor;
    for a = 1:4
        for b = a+1:4
            separation = circDistance(gait.phaseOffsets(a), gait.phaseOffsets(b));
            if separation < swingWidth - 1e-9
                error('tachikomaGaitParams:swingOverlap', ...
                    'Swing windows of legs %d and %d overlap for duty %.3f.', ...
                    a, b, gait.dutyFactor);
            end
        end
    end
end
end

function d = circDistance(a, b)
d = abs(mod(a - b + 0.5, 1) - 0.5);
d = min(d, 1 - d);
end
