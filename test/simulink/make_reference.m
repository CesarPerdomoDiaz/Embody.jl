% Makes the models and results in this folder, with which test_simulink.jl compares the importer:
%
%   matlab -batch make_reference
%
% blocks.slx has one block of each kind that the importer converts, and its settings. Each has an output of the
% model, and blocks.csv has the values that Simulink gives. blocks_r2014b.slx is the same model in the older layout.
% It was made with R2026a.

model = 'blocks';
new_system(model); load_system(model);
set_param(model, 'Solver', 'ode45', 'StopTime', 'STOP', 'RelTol', '1e-8', 'AbsTol', '1e-9', 'MaxStep', '0.01', ...
    'ReturnWorkspaceOutputs', 'on', 'SaveFormat', 'Structure', 'OutputOption', 'SpecifiedOutputTimes', ...
    'OutputTimes', '0.013:0.1:5', 'UnconnectedInputMsg', 'none', 'UnconnectedOutputMsg', 'none', ...
    'ParameterPrecisionLossMsg', 'none', 'Creator', 'Embody');
STOP = 5; K = 1.5; GAINS = [2 -3]; T = 0.1;

% Two signals and a vector of both, which most blocks get.
add_block('built-in/Sin', [model '/u'], 'Amplitude', '2', 'Frequency', '3', 'Bias', '0.3', 'SampleTime', '0', 'Position', [30 30 60 60]);
add_block('built-in/Sin', [model '/w'], 'Frequency', '2', 'Phase', 'pi/2', 'Bias', '2.5', 'SampleTime', '0', 'Position', [30 90 60 120]);
add_block('built-in/Mux', [model '/v'], 'Inputs', '2', 'Position', [100 40 105 100]);
add_line(model, 'u/1', 'v/1'); add_line(model, 'w/1', 'v/2');

% Name, type, inputs, settings
rows = {
    'constant', 'Constant', {}, {'Value', '[1 -2; 3 4]*K'}
    'constant column', 'Constant', {}, {'Value', '[1;2;3]'}
    'step', 'Step', {}, {'Time', '1.5', 'InitialValue', '-1', 'FinalValue', 'K', 'SampleTime', '0'}
    'clock', 'Clock', {}, {}
    'square', 'SignalGenerator', {}, {'WaveForm', 'square', 'Amplitude', '2', 'Frequency', '0.4'}
    'sawtooth', 'SignalGenerator', {}, {'WaveForm', 'sawtooth', 'Amplitude', '2', 'Frequency', '0.4'}
    'sine wave', 'SignalGenerator', {}, {'WaveForm', 'sine', 'Amplitude', '2', 'Frequency', '3', 'Units', 'rad/sec'}
    'pulses', 'DiscretePulseGenerator', {}, {'PulseType', 'Time based', 'Amplitude', '3', 'Period', '0.7', 'PulseWidth', '30', 'PhaseDelay', '0'}
    'ground', 'Ground', {}, {}
    'gain', 'Gain', {'u'}, {'Gain', 'K^2/2'}
    'gain of vector', 'Gain', {'v'}, {'Gain', 'GAINS'}
    'gain makes vector', 'Gain', {'u'}, {'Gain', 'GAINS'}
    'gain row', 'Gain', {'v'}, {'Gain', 'GAINS', 'Multiplication', 'Matrix(K*u)'}
    'gain matrix', 'Gain', {'v'}, {'Gain', '[1 2;3 4;5 6]', 'Multiplication', 'Matrix(K*u)'}
    'sum', 'Sum', {'u','w'}, {'Inputs', '|+-'}
    'sum of count', 'Sum', {'u','w','w'}, {'Inputs', '3'}
    'sum expands', 'Sum', {'v','u'}, {'Inputs', '-+'}
    'sum of elements', 'Sum', {'v'}, {'Inputs', '-'}
    'product', 'Product', {'u','w'}, {'Inputs', '*/'}
    'product expands', 'Product', {'u','v'}, {'Inputs', '2'}
    'product of elements', 'Product', {'v'}, {'Inputs', '*'}
    'abs', 'Abs', {'v'}, {}
    'sqrt', 'Sqrt', {'w'}, {}
    'signed sqrt', 'Sqrt', {'v'}, {'Operator', 'signedSqrt'}
    'reciprocal sqrt', 'Sqrt', {'w'}, {'Operator', 'rSqrt'}
    'cos', 'Trigonometry', {'v'}, {'Operator', 'cos'}
    'atan2', 'Trigonometry', {'u','w'}, {'Operator', 'atan2'}
    'exp', 'Math', {'u'}, {}
    'square of', 'Math', {'v'}, {'Operator', 'magnitude^2'}
    'ten to', 'Math', {'u'}, {'Operator', '10^u'}
    'pow', 'Math', {'w','u'}, {'Operator', 'pow'}
    'mod', 'Math', {'u','w'}, {'Operator', 'mod'}
    'rem', 'Math', {'u','w'}, {'Operator', 'rem'}
    'max', 'MinMax', {'u','w'}, {'Function', 'max', 'Inputs', '2'}
    'min of elements', 'MinMax', {'v'}, {'Function', 'min', 'Inputs', '1'}
    'floor', 'Rounding', {'v'}, {}
    'round', 'Rounding', {'u'}, {'Operator', 'round'}
    'fix', 'Rounding', {'u'}, {'Operator', 'fix'}
    'sign', 'Signum', {'v'}, {}
    'fcn', 'Fcn', {'v'}, {'Expr', 'K*u(1)^2 - sgn(u[2])*exp(-u(2)) + (u(1) > 0 && !(u(2) > 3))'}
    'fcn powers', 'Fcn', {'w'}, {'Expr', '-u^2^0.5 + pow(u, -1)'}
    'saturation', 'Saturate', {'v'}, {'UpperLimit', 'K', 'LowerLimit', '-1'}
    'rate limiter', 'RateLimiter', {'u'}, {'RisingSlewLimit', 'K', 'FallingSlewLimit', '-2'}
    'dead zone', 'DeadZone', {'u'}, {}
    'quantizer', 'Quantizer', {'v'}, {'QuantizationInterval', '0.3'}
    'relay', 'Relay', {'u'}, {'OnSwitchValue', '1', 'OffSwitchValue', '-1', 'OnOutputValue', 'K', 'OffOutputValue', '-3'}
    'relay at a point', 'Relay', {'u'}, {}
    'switch', 'Switch', {'v','u','w'}, {'Threshold', '1'}
    'switch above', 'Switch', {'w','u','v'}, {'Criteria', 'u2 > Threshold', 'Threshold', '-K/2'}
    'switch if not zero', 'Switch', {'w','above','u'}, {'Criteria', 'u2 ~= 0'}
    'above', 'RelationalOperator', {'u','w'}, {'Operator', '>='}
    'is nan', 'RelationalOperator', {'u'}, {'Operator', 'isNaN'}
    'logic', 'Logic', {'above','is nan','above'}, {'Operator', 'NOR', 'Inputs', '3'}
    'not', 'Logic', {'above'}, {'Operator', 'NOT'}
    'to double', 'DataTypeConversion', {'above'}, {'OutDataTypeStr', 'double'}
    'to boolean', 'DataTypeConversion', {'u'}, {'OutDataTypeStr', 'boolean'}
    'integrator', 'Integrator', {'v'}, {'InitialCondition', 'K'}
    'limited integrator', 'Integrator', {'u'}, {'LimitOutput', 'on', 'UpperSaturationLimit', '1', 'LowerSaturationLimit', '-0.2'}
    'reset integrator', 'Integrator', {'w','u'}, {'ExternalReset', 'falling', 'InitialCondition', '-1'}
    'transfer function', 'TransferFcn', {'u'}, {'Numerator', '[K 1]', 'Denominator', '[1 0.8 4]'}
    'state space', 'StateSpace', {'v'}, {'A', '[0 1;-4 -K]', 'B', 'eye(2)', 'C', '[1 0]', 'D', '[0 0]', 'InitialCondition', '[1;0]'}
    'state space 2', 'StateSpace', {'v'}, {'A', '[0 1;-4 -K]', 'B', '[1 0;0 1]', 'C', '[1 0]', 'D', '[0 0]', 'InitialCondition', '[1;0]'}
    'delay', 'TransportDelay', {'u'}, {'DelayTime', '0.25', 'InitialOutput', '0.7'}
    'hold', 'ZeroOrderHold', {'v'}, {'SampleTime', 'T'}
    'unit delay', 'UnitDelay', {'hold'}, {'SampleTime', 'T', 'InitialCondition', '-2'}
    'discrete integrator', 'DiscreteIntegrator', {'hold'}, {'SampleTime', 'T', 'InitialCondition', 'K'}
    'discrete trapezoidal', 'DiscreteIntegrator', {'hold'}, {'SampleTime', 'T', 'IntegratorMethod', 'Integration: Trapezoidal'}
    'hold u', 'ZeroOrderHold', {'u'}, {'SampleTime', 'T'}
    'discrete transfer', 'DiscreteTransferFcn', {'hold u'}, {'Numerator', '[1 0.2]', 'Denominator', '[1 -0.5 0.1]', 'SampleTime', 'T'}
    'discrete state space', 'DiscreteStateSpace', {'hold u'}, {'A', '0.5', 'D', '0', 'InitialCondition', '1', 'SampleTime', 'T'}
    'mux', 'Mux', {'v','u'}, {'Inputs', '2'}
    'demux', 'Demux', {'mux'}, {'Outputs', '[-1 1]'}
    'selector', 'Selector', {'mux'}, {'Indices', '[3 1]', 'InputPortWidth', '3'}
    'goto', 'Goto', {'v'}, {'GotoTag', 'vector'}
    'from', 'From', {}, {'GotoTag', 'vector'}
    'table', 'Lookup_n-D', {'v'}, {'NumberOfTableDimensions', '1', 'BreakpointsForDimension1', '[-1 0 2]', 'Table', '[3 1 K]'}
    'table that clips', 'Lookup_n-D', {'u'}, {'NumberOfTableDimensions', '1', 'BreakpointsForDimension1', '[-1 0 2]', 'Table', '[3;1;2]', 'ExtrapMethod', 'Clip'}
    'table 2d', 'Lookup_n-D', {'u','w'}, {'BreakpointsForDimension1', '[-1 0 2]', 'BreakpointsForDimension2', '[1 3]', 'Table', '[3 1;0 2;K 4]'}
    'scope', 'Scope', {'u','v'}, {'NumInputPorts', '2'}
    'display', 'Display', {'v'}, {}
    'to workspace', 'ToWorkspace', {'u'}, {'VariableName', 'saved'}
    'end', 'Terminator', {'w'}, {}
    };

outputs = 0; names = {};
for k = 1:size(rows, 1)
    [name, type, inputs, settings] = rows{k, :};
    x = 200 + 220 * mod(k, 6); y = 40 + 90 * floor(k / 6);
    add_block(['built-in/' type], [model '/' name], settings{:}, 'Position', [x y x+40 y+40]);
end
for k = 1:size(rows, 1)
    [name, type, inputs, settings] = rows{k, :};
    for i = 1:numel(inputs)
        add_line(model, [inputs{i} '/1'], sprintf('%s/%d', name, i), 'autorouting', 'on');
    end
end

% Blocks as they come from the library, whose settings differ from those of the built-in ones, and two subsystems.
library = {'Sum', 'simulink/Math Operations/Sum'; 'Product', 'simulink/Math Operations/Product'; ...
    'Integrator', 'simulink/Continuous/Integrator'; 'Transfer Fcn', 'simulink/Continuous/Transfer Fcn'; ...
    'Saturation', 'simulink/Discontinuities/Saturation'; 'Switch', 'simulink/Signal Routing/Switch'; ...
    'Relational', 'simulink/Logic and Bit Operations/Relational Operator'; 'Min', 'simulink/Math Operations/MinMax'; ...
    'Step', 'simulink/Sources/Step'; 'Pulse', 'simulink/Sources/Pulse Generator'; 'Sine', 'simulink/Sources/Sine Wave'};
for k = 1:size(library, 1)
    name = ['library ' library{k, 1}]; x = 200 + 220 * mod(k, 6); y = 1500 + 90 * floor(k / 6);
    add_block(library{k, 2}, [model '/' name], 'Position', [x y x+40 y+40]);
    if k == 10, set_param([model '/' name], 'Period', '2', 'PulseWidth', '50'); end
    ports = get_param([model '/' name], 'Ports'); sources = {'u', 'w', 'u'};
    for i = 1:ports(1), add_line(model, [sources{i} '/1'], sprintf('%s/%d', name, i)); end
    rows(end + 1, :) = {name, '', {}, {}};
end

inner = [model '/controller']; add_block('built-in/SubSystem', inner, 'Position', [200 1900 300 1980]);
add_block('built-in/Outport', [inner '/command'], 'Position', [500 40 530 55]);
add_block('built-in/Inport', [inner '/feed forward'], 'Position', [40 150 70 165]);
add_block('built-in/Inport', [inner '/error'], 'Position', [40 40 70 55], 'Port', '1');       % the first port, but added last
add_block('built-in/SubSystem', [inner '/integral part'], 'Position', [150 30 250 70]);
deep = [inner '/integral part'];
add_block('built-in/Inport', [deep '/in'], 'Position', [40 40 70 55]);
add_block('built-in/Integrator', [deep '/x'], 'Position', [120 30 150 60]);
add_block('built-in/Gain', [deep '/back'], 'Gain', '-1/K', 'Position', [120 100 150 130], 'BlockMirror', 'on');
add_block('built-in/Sum', [deep '/sum'], 'Position', [90 40 105 55]);
add_block('built-in/Outport', [deep '/out'], 'Position', [220 40 250 55]);
add_line(deep, 'in/1', 'sum/1'); add_line(deep, 'back/1', 'sum/2'); add_line(deep, 'sum/1', 'x/1');
add_line(deep, 'x/1', 'back/1'); add_line(deep, 'x/1', 'out/1');
add_block('built-in/Sum', [inner '/total'], 'Inputs', '++-', 'Position', [350 30 380 90]);     % the last input is open
add_line(inner, 'error/1', 'integral part/1'); add_line(inner, 'integral part/1', 'total/1');
add_line(inner, 'feed forward/1', 'total/2');
line = add_line(inner, 'total/1', 'command/1'); set_param(line, 'Name', 'command signal');
add_line(model, 'v/1', 'controller/1'); add_line(model, 'u/1', 'controller/2');
rows(end + 1, :) = {'controller', '', {}, {}};

for k = 1:size(rows, 1)
    name = rows{k, 1}; ports = get_param([model '/' name], 'Ports');
    for i = 1:ports(2)
        outputs = outputs + 1; names{end + 1} = sprintf('y%d', outputs);
        add_block('built-in/Outport', [model '/' names{end}], 'Position', [1700 30*outputs 1730 30*outputs+14]);
        add_line(model, sprintf('%s/%d', name, i), [names{end} '/1'], 'autorouting', 'on');
    end
end

data = sim(model);
t = data.get('tout'); signals = data.get('yout'); signals = signals.signals;
y = zeros(numel(t), 0); widths = zeros(1, outputs);
for k = 1:outputs
    values = signals(k).values;                              % time is the last dimension of a matrix
    if ndims(values) == 3, values = reshape(values, [], numel(t))'; end
    widths(k) = size(values, 2); y = [y double(values)];
end
file = fopen('blocks.csv', 'w');
fprintf(file, 'time');
for k = 1:outputs, for i = 1:widths(k), fprintf(file, ',%s[%d]', names{k}, i); end, end
fprintf(file, '\n');
for r = 1:numel(t), fprintf(file, '%.10g', t(r)); fprintf(file, ',%.9g', y(r, :)); fprintf(file, '\n'); end
fclose(file);

save_system(model, 'blocks.slx');
Simulink.exportToVersion(model, 'blocks_r2014b.slx', 'R2014b_SLX');
close_system(model, 0);

% Leave out what the importer does not read, such as a picture and the name of the user.
for name = {'blocks.slx', 'blocks_r2014b.slx'}
    folder = tempname; files = unzip(name{1}, folder);
    keep = files(contains(files, [filesep 'simulink' filesep]) & endsWith(files, '.xml') & ...
        ~contains(files, {'stateflow', 'plugins', 'windowsInfo', 'graphicalInterface', 'modelDictionary'}));
    keep = strrep(keep, [folder filesep], '');
    zip('part.zip', keep, folder); movefile('part.zip', name{1}); rmdir(folder, 's');
end
