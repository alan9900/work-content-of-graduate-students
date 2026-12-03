function root = research_setup
root = fileparts(mfilename('fullpath'));
assert(~ispc || ~startsWith(root,'C:','IgnoreCase',true),'Use a non-C workspace.');
addpath(fullfile(root,'baseline'),'-end');
Simulink.fileGenControl('set','CacheFolder',fullfile(root,'_work','cache'), ...
    'CodeGenFolder',fullfile(root,'_work','codegen'),'createDir',true);
end
