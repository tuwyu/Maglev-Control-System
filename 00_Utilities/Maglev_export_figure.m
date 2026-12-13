function Maglev_export_figure(fig,fileName)
% Export without making a graphics-export failure a calculation failure.
if ~isgraphics(fig,'figure')
    warning('Maglev:Export','Figure is unavailable: %s',fileName);
    return;
end
path = Maglev_result_path(fileName);
try
    exportgraphics(fig,path,'Resolution',300);
catch firstError
    try
        print(fig,path,'-dpng','-r300');
    catch secondError
        [~,name] = fileparts(fileName);
        try
            savefig(fig,Maglev_result_path([name '.fig']));
            warning('Maglev:Export','PNG failed; editable FIG saved for %s.',fileName);
        catch lastError
            warning('Maglev:Export','Could not save %s: %s / %s / %s', ...
                fileName,firstError.message,secondError.message,lastError.message);
        end
    end
end
end
