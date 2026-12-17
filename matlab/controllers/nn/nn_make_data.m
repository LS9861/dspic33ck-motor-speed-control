%% NN_MAKE_DATA - build the (e, de) -> du dataset from the fuzzy FIS
%
% The fuzzy controller is the "teacher". We sample its whole input universe
% and store what it answers, so a neural network can learn the same map.
%
% Run from matlab/simulink (after run('param.m')):
%     run('../controllers/nn/nn_make_data.m')
%
% Output (workspace + file):
%     inputs   2 x N   (row 1 = e, row 2 = de)      <- nftool input
%     targets  1 x N   (du, the controller output)  <- nftool target
%     matlab/data/nn_fuzzy_dataset.mat

here = fileparts(mfilename('fullpath'));
fis  = readfis(fullfile(here, '..', 'fuzzy', 'motor_fuzzy.fis'));

e  = -5:0.125:5;     % 81 points, the whole FIS universe of e
de = -20:0.5:20;     % 81 points, the whole FIS universe of de
[E, DE] = meshgrid(e, de);

inputs  = [E(:)'; DE(:)'];                    % 2 x N, columns are samples
targets = zeros(1, size(inputs, 2));
for k = 1:size(inputs, 2)
    targets(k) = evalfis([inputs(1,k) inputs(2,k)], fis);
end

N = size(inputs, 2);
fprintf('dataset: %d samples (e %d values x de %d values)\n', N, numel(e), numel(de));
fprintf('  du range  %+.5f .. %+.5f   mean %+.5f\n', ...
        min(targets), max(targets), mean(targets));
fprintf('  inputs   2 x %d  (columns = samples)\n', N);
fprintf('  targets  1 x %d\n', N);

save(fullfile(here, '..', '..', 'data', 'nn_fuzzy_dataset.mat'), ...
     'inputs', 'targets');
fprintf('saved matlab/data/nn_fuzzy_dataset.mat\n');
fprintf('\nNow run nftool and load:\n  Inputs  = inputs\n  Targets = targets\n  choose Matrix columns\n');
