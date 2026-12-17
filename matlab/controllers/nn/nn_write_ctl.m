function nn_write_ctl()
% NN_WRITE_CTL - write nn_ctl.m from matlab/data/nn_weights.mat
%
% The generated function takes the 2-element vector from the Mux, i.e. the
% same connection the fuzzy block had: FzMux -> controller -> FzGainDU.

here = fileparts(mfilename('fullpath'));
w = load(fullfile(here, '..', '..', 'data', 'nn_weights.mat'));
W1 = w.W1; b1 = w.b1; W2 = w.W2; b2 = w.b2;
hidden = size(W1, 1);

lines = {};
lines{end+1} = 'function du = nn_ctl(u)';
lines{end+1} = '% Neural-network controller distilled from motor_fuzzy.fis.';
lines{end+1} = sprintf('%% 2-%d-1 MLP, tanh hidden layer, linear output.', hidden);
lines{end+1} = '% Weights written by nn_train.m / nn_write_ctl.m - do not edit by hand.';
lines{end+1} = '';
lines{end+1} = '% clamp the inputs to the FIS universe (same as the fuzzy chain)';
lines{end+1} = 'e  = min(5,  max(-5,  u(1)));';
lines{end+1} = 'de = min(20, max(-20, u(2)));';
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
fprintf('wrote matlab/controllers/nn/nn_ctl.m (%d hidden units)\n', hidden);
end
