%% setup_paths.m — run once per MATLAB session, from any folder.
% Adds matlab/ and the data folders to the path, because the scripts open the CSV files by name.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'matlab'));
addpath(fullfile(root, 'data', 'identification'));
addpath(fullfile(root, 'data', 'control'));
addpath(fullfile(root, 'data', 'runs'));
fprintf('Paths added from %s\n', root);
