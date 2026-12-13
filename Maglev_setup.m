function projectRoot = Maglev_setup()
% Add only this project's source directories; keep result files off the path.
projectRoot = fileparts(mfilename('fullpath'));
folders = {'00_Utilities','01_System_Model','02_Controllers', ...
    '03_Simulink','04_Tests'};
addpath(projectRoot);
for n = 1:numel(folders)
    addpath(fullfile(projectRoot,folders{n}));
end
% Keep generated Simulink cache out of the source folder.
try
    cacheFolder = fullfile(projectRoot,'05_Results','Cache');
    codeFolder = fullfile(projectRoot,'05_Results','CodeGen');
    Simulink.fileGenControl('set','CacheFolder',cacheFolder, ...
        'CodeGenFolder',codeFolder,'createDir',true);
catch ME
    warning('Maglev:CacheSetup','Cache relocation unavailable: %s',ME.message);
end
end
