function trace = research_cycle(a,motorLossTemperature)
% An optional fixed temperature vector supports an otherwise coupled control run.
if nargin<2, motorLossTemperature=[]; end
T = a.initial;
names = research_columns;
Y = zeros(numel(a.t),numel(names));
for i = 1:numel(a.t)
    w = research_wheel(a,a.duty(i,:));
    g = research_transmit(a,w,T);
    motorTemperature = T;
    if ~isempty(motorLossTemperature), motorTemperature = motorLossTemperature; end
    m = research_motor(a,w,g,motorTemperature);
    [T,balance] = research_heat(a,w,g,m,T);
    Y(i,:) = research_record(a,w,g,m,T,balance)';
end
trace = array2table(Y,'VariableNames',names);
trace = addvars(trace,a.t+a.c.h,'Before',1,'NewVariableNames','intervalEnd_s');
end
