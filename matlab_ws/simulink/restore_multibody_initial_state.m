function restore_multibody_initial_state(restore)
%RESTORE_MULTIBODY_INITIAL_STATE Undo in-memory initial-state configuration.

if isempty(restore) || ~isfield(restore, 'entries')
    return;
end
for k = 1:size(restore.entries, 1)
    entry = restore.entries(k, :);
    set_param(entry{1}, entry{2}, entry{3});
end
end
