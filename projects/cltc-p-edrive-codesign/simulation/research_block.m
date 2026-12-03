function research_block(block)
% Level-2 interpreted blocks share exactly the same physical equations as the DOE.
block.NumDialogPrms = 1;
stage = block.DialogPrm(1).Data;
inputs = {[2],[4 46],[4 17 46],[4 17 10 46],[4 17 10 46 3]};
outputs = {[4],[17],[10],[46 3],[34]};
ni = inputs{stage}; no = outputs{stage};
block.NumInputPorts = numel(ni); block.NumOutputPorts = numel(no);
for i = 1:numel(ni)
    block.InputPort(i).Dimensions = ni(i);
    block.InputPort(i).DatatypeID = 0; block.InputPort(i).DirectFeedthrough = true;
end
for i = 1:numel(no)
    block.OutputPort(i).Dimensions = no(i); block.OutputPort(i).DatatypeID = 0;
end
block.SampleTimes = [-1 0];
block.SimStateCompliance = 'DefaultSimState';
block.RegBlockMethod('Outputs',@compute);
end

function compute(b)
model = get_param(bdroot(b.BlockHandle),'Name');
a = get_param([model '/Thermal states'],'UserData');
u = cell(1,b.NumInputPorts);
for i = 1:numel(u), u{i} = b.InputPort(i).Data; end
switch b.DialogPrm(1).Data
    case 1, y = research_wheel(a,u{:});
    case 2, y = research_transmit(a,u{:});
    case 3, y = research_motor(a,u{:});
    case 4
        [y,balance] = research_heat(a,u{:});
        b.OutputPort(2).Data = balance;
    case 5, y = research_record(a,u{:});
end
b.OutputPort(1).Data = y;
end
