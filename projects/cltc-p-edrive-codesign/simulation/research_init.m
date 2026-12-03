function research_init(model)
research_setup;
ws = get_param(model,'ModelWorkspace');
c = research_inputs;
if ws.hasVariable('researchConfig'), c = ws.getVariable('researchConfig'); end
x = c.x0;
if ws.hasVariable('researchDesign'), x = ws.getVariable('researchDesign'); end
a = research_prepare(c,x);
assert(a.n==35);
ws.assignin('taskSignal',[a.t,a.duty]);
ws.assignin('initialTemperature',a.initial);
ws.assignin('intervalSeconds',c.h);
ws.assignin('lastIntervalStart',a.t(end));
set_param([model '/Thermal states'],'UserData',a);
end
