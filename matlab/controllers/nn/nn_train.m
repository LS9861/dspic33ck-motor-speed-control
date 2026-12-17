function nn_train(hidden)
% NN_TRAIN - train the 2-H-1 network that copies the fuzzy controller.
%
%   run('../controllers/nn/nn_train.m')               % default 20 hidden
%   nn_train(30)
%
% It does the same as the nftool app (same data, same training), then
%   - reports the fit against the FIS
%   - saves the weights to matlab/data/nn_weights.mat
%   - rewrites matlab/controllers/nn/nn_ctl.m with the weights embedded
%
% The network runs on raw values (no input/output normalization), so the
% exported weights can be used directly in a MATLAB Function block.

if nargin < 1
    hidden = 20;
end

here = fileparts(mfilename('fullpath'));
data = load(fullfile(here, '..', '..', 'data', 'nn_fuzzy_dataset.mat'));
X = data.inputs;      % 2 x N
T = data.targets;     % 1 x N

rng(1);
net = feedforwardnet(hidden);
net.trainFcn = 'trainlm';
net.divideFcn = 'dividerand';
net.divideParam.trainRatio = 0.70;
net.divideParam.valRatio   = 0.15;
net.divideParam.testRatio  = 0.15;
net.trainParam.showWindow = false;
net.trainParam.epochs = 500;
net.trainParam.max_fail = 20;

% raw values in, raw values out (no mapminmax)
net.inputs{1}.processFcns = {};
net.outputs{2}.processFcns = {};

net = train(net, X, T);
Y = net(X);
err = Y - T;

fprintf('network: 2-%d-1, hidden tanh, output linear\n', hidden);
fprintf('  R       %.4f\n', corr(Y(:), T(:)));
fprintf('  RMS     %.2e  (du range %.3f)\n', sqrt(mean(err.^2)), max(T) - min(T));
fprintf('  max|e|  %.2e\n', max(abs(err)));

% ---- verify the hand-written form equals the network ----------------
W1 = net.IW{1};      % hidden x 2
b1 = net.b{1};       % hidden x 1
W2 = net.LW{2,1};    % 1 x hidden
b2 = net.b{2};       % 1
Yh = W2 * tanh(W1 * X + repmat(b1, 1, size(X,2))) + repmat(b2, 1, size(X,2));
fprintf('  hand-written MLP matches net(): max diff %.2e\n', max(abs(Yh(:) - Y(:))));

save(fullfile(here, '..', '..', 'data', 'nn_weights.mat'), 'W1', 'b1', 'W2', 'b2');
fprintf('saved matlab/data/nn_weights.mat\n');

% ---- write nn_ctl.m with the weights ---------------------------------
write_ctl(here, W1, b1, W2, b2, hidden);
end

% ------------------------------------------------------------------------
function write_ctl(here, W1, b1, W2, b2, hidden)
lines = {};
lines{end+1} = sprintf('function du = nn_ctl(e, de)');
lines{end+1} = '% Neural-network controller distilled from motor_fuzzy.fis.';
lines{end+1} = sprintf('%% 2-%d-1 MLP, tanh hidden layer, linear output.', hidden);
lines{end+1} = '% Weights written by nn_train.m - do not edit by hand.';
lines{end+1} = '';
lines{end+1} = '% clamp the inputs to the FIS universe (same as the fuzzy chain)';
lines{end+1} = 'e  = min(5,  max(-5,  e));';
lines{end+1} = 'de = min(20, max(-20, de));';
lines{end+1} = '';
lines{end+1} = '% hidden layer';
lines{end+1} = ['W1 = ' mat2str(W1, 8) ';'];
lines{end+1} = ['b1 = ' mat2str(b1, 8) ';'];
lines{end+1} = '% output layer';
lines{end+1} = ['W2 = ' mat2str(W2, 8) ';'];
lines{end+1} = ['b2 = ' mat2str(b2, 8) ';'];
lines{end+1} = '';
lines{end+1} = 'h  = tanh(W1 * [e; de] + b1);';
lines{end+1} = 'du = W2 * h + b2;';
lines{end+1} = 'end';

fid = fopen(fullfile(here, 'nn_ctl.m'), 'w');
fprintf(fid, '%s\n', lines{:});
fclose(fid);
fprintf('wrote matlab/controllers/nn/nn_ctl.m\n');
end
