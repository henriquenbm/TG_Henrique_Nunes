function [Fz_frontR, Fz_frontL, Fz_rearR, Fz_rearL] = normal_load(ay, app)

% This code considers both elastic and geometric weight transfer to
% determine the load in each wheel

g = 9.81;

a = app.userdata.a;
L = app.userdata.L;
b = L - a;
m = app.userdata.m;
nsm = app.userdata.nsm; % non-suspended mass of one wheel
sm = max(m - 4*nsm, 1e-3);
CGh = app.userdata.CGh; % complete vehicle CG height
CGhnsm = app.userdata.CGhnsm;

% Sprung mass CG height derived from complete vehicle CG height
CGh_sm = (m * CGh - 4 * nsm * CGhnsm) / sm;

Vx = app.userdata.Vx;
rho = app.userdata.rho;
A = app.userdata.A;
Cl_total = app.userdata.Cl_total;
AeroBal = app.userdata.AeroBal;
if abs(AeroBal) > 1
    AeroBal = AeroBal / 100;
end

KspringF = app.userdata.KspringF;
MRspringF = app.userdata.MRspringF;
KarbF = app.userdata.KarbF;
MRarbF = app.userdata.MRarbF;
tf = app.userdata.tf;
RCf = app.userdata.RCf;

KspringR = app.userdata.KspringR;
MRspringR = app.userdata.MRspringR;
KarbR = app.userdata.KarbR;
MRarbR = app.userdata.MRarbR;
tr = app.userdata.tr;
RCr = app.userdata.RCr;

% Stiffness

WRf = KspringF/(MRspringF^2); % wheel Rate
ARTsf = (tf^2)*WRf*tan(pi()/180)*0.5; % anti roll torque spring front
ARTaf = KarbF/(MRarbF^2); % anti roll torque arb front

RMf = ARTsf + ARTaf; % total front


WRr = KspringR/(MRspringR^2); % wheel Rate
ARTsr = (tr^2)*WRr*tan(pi()/180)*0.5; % anti roll torque spring rear
ARTar = KarbR/(MRarbR^2); % anti roll torque arb rear

RMr = ARTsr + ARTar; % total rear

RM = RMf + RMr; % total
if RM <= 0
    fracF = 0.5;
    fracR = 0.5;
else
    fracF = RMf / RM;
    fracR = RMr / RM;
end

% elastic weight transfer 

RC = (RCf*b + RCr*a)/L;

WTef = (sm*ay*(CGh_sm - RC)*fracF)/tf;

WTer = (sm*ay*(CGh_sm - RC)*fracR)/tr;

% geometric weight transfer

WTgf = (b/L)*sm*ay*RCf/tf;

WTgr = (a/L)*sm*ay*RCr/tr;

% nsm weight transfer

WTnsmf = 2*nsm*ay*CGhnsm/tf;

WTnsmr = 2*nsm*ay*CGhnsm/tr;

% aerodynamics

Fz_aero_total = 0.5 * rho * Cl_total * A * Vx^2;

Fz_aero_front = Fz_aero_total * AeroBal;
Fz_aero_rear  = Fz_aero_total * (1 - AeroBal);

% Static + Aero half-axle vertical loads
Fz_f_half = max(0, (b/L*m)*g/2 + Fz_aero_front/2);
Fz_r_half = max(0, (a/L*m)*g/2 + Fz_aero_rear/2);

% Total lateral load transfer per axle before wheel lift-off
WT_f = WTef + WTgf + WTnsmf;
WT_r = WTer + WTgr + WTnsmr;

% Wheel lift-off with roll moment redistribution between axles
if abs(WT_f) > Fz_f_half && abs(WT_r) <= Fz_r_half
    excess_moment_f = (abs(WT_f) - Fz_f_half) * tf * sign(WT_f);
    WT_f = Fz_f_half * sign(WT_f);
    WT_r = WT_r + excess_moment_f / tr;
    if abs(WT_r) > Fz_r_half
        WT_r = Fz_r_half * sign(WT_r);
    end
elseif abs(WT_r) > Fz_r_half && abs(WT_f) <= Fz_f_half
    excess_moment_r = (abs(WT_r) - Fz_r_half) * tr * sign(WT_r);
    WT_r = Fz_r_half * sign(WT_r);
    WT_f = WT_f + excess_moment_r / tf;
    if abs(WT_f) > Fz_f_half
        WT_f = Fz_f_half * sign(WT_f);
    end
else
    if abs(WT_f) > Fz_f_half
        WT_f = Fz_f_half * sign(WT_f);
    end
    if abs(WT_r) > Fz_r_half
        WT_r = Fz_r_half * sign(WT_r);
    end
end

% Outputs
Fz_frontR = max(0, Fz_f_half + WT_f);
Fz_frontL = max(0, Fz_f_half - WT_f);
Fz_rearR  = max(0, Fz_r_half + WT_r);
Fz_rearL  = max(0, Fz_r_half - WT_r);

end
