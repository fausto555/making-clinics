% function gripperConfig = gripperMotion(t_start, t_end, isClosed, close, timeVec)
% % Genera configurazioni interpolate per il gripper tra t_start e t_end
% % INPUT:
% %   t_start, t_end : intervallo temporale
% %   isClosed       : initial state of gripper, true -> closed, false -> open
% %   close          : true -> close, false -> open      
% %   timeVec        : vettore temporale globale
% % OUTPUT:
% %   gripperConfig  : Nx2 configurazioni [left, right] per ogni istante in timeVec
% 
%     % Valori target
%     gripper_open = 0.0;   % rad
%     gripper_closed = pi/5; % rad
% 
%     % Trova gli indici interessati
%     idx = (timeVec >= t_start) & (timeVec <= t_end);
%     t_segment = timeVec(idx);
% 
%     % Angolo iniziale e finale in base a isClosed
%     if close
%         if isClosed
%             startVal = gripper_closed;
%             endVal = gripper_closed;
%         else
%             startVal = gripper_open;
%             endVal = gripper_closed;
%         end
%     else
%         if isClosed
%             startVal = gripper_closed;
%             endVal = gripper_open;
%         else
%             startVal = gripper_open;
%             endVal = gripper_open;
%         end
%     end
% 
%     % Interpolazione lineare
%     grip_profile = linspace(startVal, endVal, length(t_segment))';
% 
%     % Assegna configurazione simmetrica
%     gripperConfig = nan(length(timeVec), 2);  % inizializza
%     gripperConfig(idx, 1) =  grip_profile;     % dito sinistro
%     gripperConfig(idx, 2) = -grip_profile;     % dito destro
% end



function gripperConfig = gripperMotion(t_start, t_end, angle_start, angle_end, timeVec)
% Genera la traiettoria interpolata tra due angoli del gripper
%
% INPUT:
%   t_start      - tempo di inizio interpolazione
%   t_end        - tempo di fine interpolazione
%   angle_start  - angolo iniziale (in radianti)
%   angle_end    - angolo finale (in radianti)
%   timeVec      - vettore temporale globale
%
% OUTPUT:
%   gripperConfig - Nx2 array con configurazioni [left, right] in ogni istante

    % Seleziona intervallo interessato
    idx = (timeVec >= t_start) & (timeVec <= t_end);
    t_segment = timeVec(idx);

    % Inizializza con NaN
    gripperConfig = nan(length(timeVec), 2);

    % Interpolazione lineare tra angle_start e angle_end
    if ~isempty(t_segment)
        grip_profile = linspace(angle_start, angle_end, length(t_segment))';
        gripperConfig(idx, 1) =  grip_profile;     % dito sinistro
        gripperConfig(idx, 2) = -grip_profile;     % dito destro
    end
end
