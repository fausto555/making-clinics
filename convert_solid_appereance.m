clear all
close all
clc

modelName = 'remover';  % Sostituisci con il nome del tuo modello (senza .slx)
model = load_system(modelName);

stepFolder = fullfile(pwd, 'imported_files','prova_remover');



% Trova tutti i blocchi Simscape
allBlocks = find_system(modelName);

% Prealloca risultato
fileSolidBlocks = {};


% Scansiona tutti i blocchi alla ricerca del parametro 'FileName'
for i = 1:length(allBlocks)
    try
        % Prova a leggere il parametro 'FileName'
        fileName = get_param(allBlocks{i}, 'ExtGeomFileName');

        
        % Se ci riesce, aggiungi il blocco alla lista
        if ~isempty(fileName)
            fileSolidBlocks{end+1,1} = allBlocks{i};
            fileSolidBlocks{end,2} = fileName;
        end
    catch
        % Ignora blocchi che non hanno il parametro 'FileName'
        continue;
    end
end

% % Mostra i blocchi trovati
% if isempty(fileSolidBlocks)
%     disp('Nessun blocco File Solid trovato.');
% else
%     disp('Blocchi File Solid trovati (nome blocco e file associato):');
%     for i = 1:size(fileSolidBlocks,1)
%         fprintf('%s --> %s\n', fileSolidBlocks{i,1}, fileSolidBlocks{i,2});
%     end
% end



for i = 1:size(fileSolidBlocks,1)
    block = fileSolidBlocks{i,1};

    % Cambia Visual Properties da 'Simple' a 'FromFile'
     
    try
        name = get_param(block,'ExtGeomFileName');
        fullname = fullfile(stepFolder,name);
        set_param(block, 'ExtGeomFileName', fullname);
        % set_param(block, 'GraphicVisPropType', 'FromFile');
        
        % set_param(block, 'GraphicVisPropType','SimpleVisualProperties');

        fprintf('Aggiornato: %s\n', block);
    catch ME
        fprintf('Errore su %s: %s\n', block, ME.message);
    end
end

save_system(modelName);
