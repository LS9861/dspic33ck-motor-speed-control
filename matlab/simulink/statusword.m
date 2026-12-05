function dtc = statusword(code_in)
%#codegen
% Diagnostic trouble code mask, telemetry channel 11.
%
% Each DTC number is a bit position, so several faults can be reported at once:
%
%   DTC 1 motor over-current   bit0 = 1
%   DTC 2 motor over-voltage   bit1 = 2
%   DTC 3 comm fault           bit2 = 4
%   DTC 4 motor fault          bit3 = 8
%   DTC 5 reserved             bit4 = 16
%   DTC 6 reserved             bit5 = 32
%
% Example: over-current + comm fault -> 1 + 4 = 5.
% The plotter decodes every set bit, so simultaneous faults are all visible.
%
% This block is a pass-through with a range guard: the safety chart decides
% which bits are set, this function only protects the channel from junk.
dtc = 0.0;
if code_in >= 0.0 && code_in <= 63.0
    dtc = code_in;
end
end
