function variant = tachikomaMultibodyControllerVariant(newVariant)
%TACHIKOMAMULTIBODYCONTROLLERVARIANT Get or set the multibody controller variant.
%   The Simulink wrapper cannot receive a variant string as a model argument
%   in the current harness, so bench scripts use this small persistent store
%   to select 'multibody', 'multibody_baseline', or 'multibody_wip'. The
%   default is 'multibody'.

persistent current
if isempty(current)
    current = 'multibody';
end
if nargin >= 1
    if ischar(newVariant) || isstring(newVariant)
        current = char(newVariant);
    else
        error('tachikomaMultibodyControllerVariant:invalidInput', ...
            'Variant must be a character vector or string.');
    end
end
variant = current;
end
