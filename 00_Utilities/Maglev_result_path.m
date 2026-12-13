function filePath = Maglev_result_path(fileName)
% Resolve result paths independently of the Current Folder.
root = fileparts(fileparts(mfilename('fullpath')));
if isappdata(0,'Maglev_ActiveRun')
    output = getappdata(0,'Maglev_ActiveRun');
else
    output = fullfile(root,'05_Results','Manual');
end
[~,~,ext] = fileparts(fileName);
switch lower(ext)
    case {'.png','.fig','.pdf'}
        sub = 'Figures';
    case '.csv'
        sub = 'Tables';
    case '.mat'
        sub = 'Simulation_Data';
    otherwise
        sub = 'Calculation_Logs';
end
folder = fullfile(output,sub);
if ~isfolder(folder), mkdir(folder); end
filePath = fullfile(folder,fileName);
end
