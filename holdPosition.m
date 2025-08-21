function qSol = holdPosition(tStart, tEnd, dt, qInit)
    tVec = tStart+dt : dt : tEnd;
    qSol = repmat(qInit, length(tVec), 1);
end
