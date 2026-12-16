function matlabWsDir = resolve_tachikoma_matlab_ws()
%RESOLVE_TACHIKOMA_MATLAB_WS Locate the repository matlab_ws directory.
%   Batch jobs copy entry-point functions into temporary task folders, so
%   deriving the repository root only from mfilename can point at that copy.
%   Prefer the source-tree location when it is valid, then fall back to the
%   batch job current folder.

candidates = {};
here = fileparts(mfilename('fullpath'));
candidates{end + 1} = fileparts(here);
candidates{end + 1} = fullfile(pwd, 'matlab_ws');
candidates{end + 1} = pwd;

matlabWsDir = ''; %#ok<NASGU>
for k = 1:numel(candidates)
    candidate = candidates{k};
    if isfolder(fullfile(candidate, 'plant')) && ...
            isfolder(fullfile(candidate, 'simulink')) && ...
            isfile(fullfile(candidate, 'control', 'updateFrameController4Leg.m'))
        matlabWsDir = candidate;
        return;
    end
end

error('resolve_tachikoma_matlab_ws:notFound', ...
    'Could not locate matlab_ws. Last current folder: %s', pwd);
end
