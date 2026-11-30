%% YM - [AMM]

function [ay, N] = YM2(beta, delta, app)

%% parameters

a = app.userdata.a;
L = app.userdata.L;
b = L - a;
m = app.userdata.m;

Vx = max(app.userdata.Vx, 1.0);

tr = app.userdata.tr;
tf = app.userdata.tf;

camber_f = app.userdata.camberf; 
camber_r  = app.userdata.camberr;
roll_camber_f = app.userdata.rollcamberf;
roll_camber_r = app.userdata.rollcamberr;

steeringmap = app.userdata.steeringmap;
ackermanmap = app.userdata.ackermanmap;
SteeringRatio = app.userdata.SteeringRatio;
toefront = app.userdata.toefront;
toerear = app.userdata.toerear;


% Ackermann 

delta_abs = abs(delta);


delta_diff = interp1(steeringmap ./ SteeringRatio, ackermanmap, delta_abs, 'linear', 'extrap');

if delta_abs < 0.0001
    deltafl = -toefront; 
    deltafr = toefront;  
else
    % Distribute the difference symmetrically around the reference mean angle
    ang_in  = delta_abs + (delta_diff / 2);
    ang_out = delta_abs - (delta_diff / 2);

    % Distribute to Left and Right keeping original sign and toe logic
    if delta > 0
        deltafl = ang_in - toefront;  
        deltafr = ang_out + toefront; 
    else
        deltafl = -(ang_out) - toefront; 
        deltafr = -(ang_in) + toefront;  
    end
end

deltarr = toerear;
deltarl = -toerear;

%% Actual Slips Calculation

Cf = -35000; % Initial Values for iteration
Cr = -35000; % [N/rad]

denom_init = m - (Cf*a - Cr*b)/Vx^2;
if abs(denom_init) < 1e-3
    ay = 0;
else
    ay = ((beta*(Cf+Cr))-Cf*delta)/denom_init; % theoretical lateral acceleration given the cornering stiffnesses
end


error = 1;
iter = 0;
max_iter = 200;

while abs(error) > 0.01 && iter < max_iter
    iter = iter + 1;

    r = ay/Vx;

    % Longitudinal velocities at each wheel (protected against zero/negative)
    vx_FR = max(Vx + r*tf/2, 0.5);
    vx_FL = max(Vx - r*tf/2, 0.5);
    vx_RR = max(Vx + r*tr/2, 0.5);
    vx_RL = max(Vx - r*tr/2, 0.5);

    % Slip angles
    alphaFR = (Vx*beta + r*a)/vx_FR - deltafr;
    alphaFL = (Vx*beta + r*a)/vx_FL - deltafl;
    alphaRR = (Vx*beta - r*b)/vx_RR - deltarr;
    alphaRL = (Vx*beta - r*b)/vx_RL - deltarl;

    % Load
    [Fz_frontR, Fz_frontL, Fz_rearR, Fz_rearL] = normal_load(ay, app);
    
    % Inclination angle (IA) in tire frame:
    % Negative static camber (camber_f < 0) tilts the top of both wheels inward
    % (producing IA_FR < 0 -> +Fy on right wheel, and IA_FL > 0 -> -Fy on left wheel).
    % Positive roll camber (roll_camber_f > 0) tilts the wheels outward with body roll in a turn.
    IA_FL = -camber_f + roll_camber_f * ay;
    IA_FR = +camber_f + roll_camber_f * ay;
    IA_RL = -camber_r + roll_camber_r * ay;
    IA_RR = +camber_r + roll_camber_r * ay;

    % Chamada atualizada do Eval_TIR passando o IA no 4º argumento:
    [~, Fyfront_right, Mzfront_right] = Eval_TIR(Fz_frontR, 0, alphaFR, IA_FR, app.userdata.TIRE);
    [~, Fyfront_left,  Mzfront_left]  = Eval_TIR(Fz_frontL, 0, alphaFL, IA_FL, app.userdata.TIRE);
    [~, Fyrear_right,  Mzrear_right]  = Eval_TIR(Fz_rearR,  0, alphaRR, IA_RR, app.userdata.TIRE);
    [~, Fyrear_left,   Mzrear_left]   = Eval_TIR(Fz_rearL,  0, alphaRL, IA_RL, app.userdata.TIRE);

    % Project tire lateral forces onto vehicle lateral axis
    Fy_veh_FR = Fyfront_right * cos(deltafr);
    Fy_veh_FL = Fyfront_left  * cos(deltafl);
    Fy_veh_RR = Fyrear_right  * cos(deltarr);
    Fy_veh_RL = Fyrear_left   * cos(deltarl);

    ay_new = (Fy_veh_FR + Fy_veh_FL + Fy_veh_RR + Fy_veh_RL)/m;
    %ay_new = (Fyfront_right + Fyfront_left + Fyrear_right + Fyrear_left)/m;

    error = ay_new - ay;

    ay = ay * 0.8 + ay_new * 0.2;
end


%% Calculate Yaw Moment

Mz_total = Mzfront_right + Mzfront_left + Mzrear_right + Mzrear_left;

N = (Fy_veh_FR + Fy_veh_FL)*a - (Fy_veh_RL + Fy_veh_RR)*b + Mz_total;
end
