function overrides = tachikomaControllerParamOverrides(newOverrides)
%TACHIKOMACONTROLLERPARAMOVERRIDES Get or set experiment-only parameter overrides.
%   This persistent store is intended for parameter-sweep scripts. Passing a
%   struct replaces the override set; passing [] clears it. Production runs
%   should use the explicit variants in tachikomaControllerParams with no
%   overrides installed.

persistent current
if isempty(current)
    current = struct();
end
if nargin >= 1
    if isempty(newOverrides)
        current = struct();
    elseif isstruct(newOverrides)
        current = newOverrides;
    else
        error('tachikomaControllerParamOverrides:invalidInput', ...
            'Overrides must be a struct or [].');
    end
end
overrides = current;
end
