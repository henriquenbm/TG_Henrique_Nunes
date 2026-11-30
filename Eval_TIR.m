%%% Evaluate TIR (Compatível com ambos os pneus - MF 5.2)

function [Fx, Fy, Mz] = Eval_TIR(Fz, SR, SA, IA, TIRE)

if Fz <= 0
    Fx = 0;
    Fy = 0;
    Mz = 0;
else 
    %% Boundaries check

    SA(SA < TIRE.ALPMIN) = TIRE.ALPMIN;
    SA(SA > TIRE.ALPMAX) = TIRE.ALPMAX;

    SR(SR < TIRE.KPUMIN) = TIRE.KPUMIN;
    SR(SR > TIRE.KPUMAX) = TIRE.KPUMAX;

    if isfield(TIRE, 'CAMMIN') && isfield(TIRE, 'CAMMAX')
        cam_lim = max(abs(TIRE.CAMMIN), abs(TIRE.CAMMAX));
        IA(IA < -cam_lim) = -cam_lim;
        IA(IA >  cam_lim) =  cam_lim;
    end

    if isfield(TIRE, 'LFZ0')
        LFZ0 = TIRE.LFZ0;
    elseif isfield(TIRE, 'LFZO')
        LFZ0 = TIRE.LFZO;
    else
        LFZ0 = 1;
    end

    if isfield(TIRE, 'LKYC')
        LKYC = TIRE.LKYC;
    elseif isfield(TIRE, 'LGAY')
        LKYC = TIRE.LGAY;
    else
        LKYC = 1;
    end

    Fznom = TIRE.FZNOMIN * LFZ0;
    dFz = (Fz - Fznom) / Fznom;
    IAy = IA * LKYC;

    %------------------------------------------------------------
    %% Cálculo de Fx
    
    % Combined Slip Parameters
    SHxa = TIRE.RHX1;
    Exa  = TIRE.REX1 + TIRE.REX2 * dFz;
    Cxa  = TIRE.RCX1;
    Bxa  = TIRE.RBX1 * cos(atan(TIRE.RBX2 * SR)) * TIRE.LXAL; % MF52
    SAs  = SA + SHxa; 
    
    Gxao = cos(Cxa * atan(Bxa * SHxa - Exa * (Bxa * SHxa - atan(Bxa * SHxa))));
    Gxa  = cos(Cxa * atan(Bxa * SAs - Exa * (Bxa * SAs - atan(Bxa * SAs)))) ./ Gxao;
    
    % Pure Slip
    SHx = (TIRE.PHX1 + TIRE.PHX2 * dFz) * TIRE.LHX;
    SVx = Fz * (TIRE.PVX1 + TIRE.PVX2 * dFz) * TIRE.LVX * TIRE.LMUX;
    SRx = SR + SHx;
    Cx  = TIRE.PCX1 * TIRE.LCX;
    mux = (TIRE.PDX1 + TIRE.PDX2 * dFz) * (1 - (TIRE.PDX3 * IA^2)) * TIRE.LMUX;
    Dx  = mux * Fz;
    Kxk = Fz * (TIRE.PKX1 + TIRE.PKX2 * dFz) * exp(TIRE.PKX3 * dFz) * TIRE.LKX;
    Ex  = (TIRE.PEX1 + TIRE.PEX2 * dFz + TIRE.PEX3 * (dFz^2)) * (1 - TIRE.PEX4 * sign(SRx)) * TIRE.LEX;
    Ex(Ex > 1) = 1;
    Bx  = Kxk ./ (Cx .* Dx);
    
    % Fx
    Fx0 = Dx .* sin(Cx .* atan(Bx .* SRx - Ex .* (Bx .* SRx - atan(Bx .* SRx)))) + SVx;
    Fx  = Gxa .* Fx0;
    
    %----------------------------------------------------------
    %% Cálculo de Fy
    
    % Combined Slip
    Byk  = TIRE.RBY1 .* cos(atan(TIRE.RBY2 .* (SA - TIRE.RBY3))) .* TIRE.LYKA;
    Cyk  = TIRE.RCY1;
    Eyk  = TIRE.REY1 + TIRE.REY2 * dFz;
    SHyk = TIRE.RHY1 + TIRE.RHY2 * dFz;
    
    SRs  = SR + SHyk;
    
    Gyk0 = cos(Cyk .* atan((Byk .* SHyk - Eyk .* (Byk .* SHyk - atan(Byk .* SHyk)))));
    Gyk  = cos(Cyk .* atan(Byk .* SRs - Eyk .* (Byk .* SRs - atan(Byk .* SRs)))) ./ Gyk0;
    
    muy  = (TIRE.PDY1 + TIRE.PDY2 * dFz) * (1 - TIRE.PDY3 * (IAy^2)) * TIRE.LMUY;
    
    DVyk = muy * Fz .* (TIRE.RVY1 + TIRE.RVY2 * dFz + TIRE.RVY3 * IAy) .* cos(atan(TIRE.RVY4 * SA));
    SVyk = DVyk .* sin(TIRE.RVY5 * atan(TIRE.RVY6 * SR)) * TIRE.LVYKA;
    
    % Pure Slip
    SVyg = Fz * (TIRE.PVY3 + TIRE.PVY4 * dFz) * IAy * TIRE.LMUY;
    SVy  = Fz * (TIRE.PVY1 + TIRE.PVY2 * dFz) * TIRE.LVY * TIRE.LMUY + SVyg;
    
    Kya  = TIRE.PKY1 * Fznom * sin(2 * atan(Fz / (TIRE.PKY2 * Fznom))) * (1 - TIRE.PKY3 * abs(IAy)) * TIRE.LKY;
    
    SHy  = (TIRE.PHY1 + TIRE.PHY2 * dFz) * TIRE.LHY + TIRE.PHY3 * IAy;
    SAy  = SA + SHy;
    
    Cy   = TIRE.PCY1 * TIRE.LCY;
    Dy   = muy * Fz;
    Ey   = (TIRE.PEY1 + TIRE.PEY2 * dFz) * (1 - (TIRE.PEY3 + TIRE.PEY4 * IAy) .* sign(SAy)) * TIRE.LEY;
    Ey(Ey > 1) = 1;
    By   = Kya ./ (Cy .* Dy);
          
    % Fy
    Fy0  = Dy .* sin(Cy .* atan(By .* SAy - Ey .* (By .* SAy - atan(By .* SAy)))) + SVy;
    Fy   = Gyk .* Fy0 + SVyk;

    %----------------------------------------------------------
    %% Cálculo de Mz (Self-Aligning Torque - MF 5.2)
    
    % Compatibilidade entre LGAZ (Pneu 1) e LKZC (Pneu 1 e 2)
    if isfield(TIRE, 'LGAZ')
        LGAZ = TIRE.LGAZ;
    elseif isfield(TIRE, 'LKZC')
        LGAZ = TIRE.LKZC;
    else
        LGAZ = 1;
    end
    
    IAz = IA * LGAZ;
    
    % 1. Pneumatic Trail (t)
    SHt = TIRE.QHZ1 + TIRE.QHZ2 * dFz + (TIRE.QHZ3 + TIRE.QHZ4 * dFz) * IAz;
    SAt = SA + SHt;
    
    Bt  = (TIRE.QBZ1 + TIRE.QBZ2 * dFz + TIRE.QBZ3 * (dFz^2)) .* (1 + TIRE.QBZ4 * IAz + TIRE.QBZ5 * abs(IAz)) .* TIRE.LKY ./ TIRE.LMUY;
    Ct  = TIRE.QCZ1;
    Dt  = Fz .* (TIRE.QDZ1 + TIRE.QDZ2 * dFz) .* (1 + TIRE.QDZ3 * IAz + TIRE.QDZ4 * (IAz^2)) .* (TIRE.UNLOADED_RADIUS / Fznom) .* TIRE.LTR;
    Et  = (TIRE.QEZ1 + TIRE.QEZ2 * dFz + TIRE.QEZ3 * (dFz^2)) .* (1 + (TIRE.QEZ4 + TIRE.QEZ5 * IAz) .* (2 / pi) .* atan(Bt .* Ct .* SAt));
    Et(Et > 1) = 1;
    
    % 2. Residual Torque (Mzr)
    Kya_safe = Kya;
    Kya_safe(abs(Kya_safe) < 1e-6) = 1e-6;
    
    SHf = SHy + SVy ./ Kya_safe;
    SAr = SA + SHf;
    Br  = (TIRE.QBZ9 .* TIRE.LKY ./ TIRE.LMUY) + TIRE.QBZ10 .* By .* Cy;
    Cr  = 1;
    Dr  = Fz .* ((TIRE.QDZ6 + TIRE.QDZ7 * dFz) .* TIRE.LRES + (TIRE.QDZ8 + TIRE.QDZ9 * dFz) .* IAz) .* TIRE.UNLOADED_RADIUS .* TIRE.LMUY;
    
    % 3. Combined Slip Equivalent Slip Angles
    SAt_eq = sqrt(SAt.^2 + ((Kxk ./ Kya_safe).^2) .* (SR.^2)) .* sign(SAt);
    SAr_eq = sqrt(SAr.^2 + ((Kxk ./ Kya_safe).^2) .* (SR.^2)) .* sign(SAr);
    
    t   = Dt .* cos(Ct .* atan(Bt .* SAt_eq - Et .* (Bt .* SAt_eq - atan(Bt .* SAt_eq)))) .* cos(SA);
    Mzr = Dr .* cos(Cr .* atan(Br .* SAr_eq)) .* cos(SA);
    
    % Força lateral sob escorregamento combinado sem SVyk
    Fy_prime = Gyk .* Fy0;
    
    % Braço de momento de Fx (s)
    s = (TIRE.SSZ1 + TIRE.SSZ2 .* (Fy ./ Fznom) + (TIRE.SSZ3 + TIRE.SSZ4 .* dFz) .* IAz) .* TIRE.UNLOADED_RADIUS .* TIRE.LS;
    
    % Torque Autoalinhante Total
    Mz = -t .* Fy_prime + Mzr + s .* Fx;

end
