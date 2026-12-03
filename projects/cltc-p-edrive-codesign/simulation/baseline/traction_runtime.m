function root = traction_runtime()
%TRACTION_RUNTIME Keep Simulink generated files inside the project directory.
root = fileparts(mfilename('fullpath'));
if ispc
    assert(~startsWith(root,'C:','IgnoreCase',true), ...
        'Use a project copy on a non-C drive.');
end
Simulink.fileGenControl('set','CacheFolder',fullfile(root,'_work','matlab-cache'), ...
    'CodeGenFolder',fullfile(root,'_work','matlab-codegen'),'createDir',true);
end
