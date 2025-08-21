function T = makePose(R, wp)
    % Crea una matrice di trasformazione omogenea 4x4
    % R  = matrice di rotazione 3x3
    % wp = vettore posizione (3x1)
    T = [R, wp(:); 0 0 0 1];
end
