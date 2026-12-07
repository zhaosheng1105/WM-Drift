function [targetCommand, state] = wm_slip_allocate(state, ctx, vRef_SI, courseRef, betaRef, rRef_SI, aTanFF_SI, aLatFF_SI, yawAccFF_SI, yawPriority)
% Unified mu-aware combined-slip wheel-slip allocator for 4WD drift control.
if nargin < 10 || isempty(yawPriority), yawPriority = 1.15; end
m = ctx.options.nativeTire;
b = m.vehicle;
s = b.scale;
tire = state.tire;
x = state.x;
v = hypot(x(4), x(5)) * s.speed;
yawRate = x(6) / s.time;
beta = atan2(x(5), x(4));
course = x(3) + beta;
courseError = atan2(sin(courseRef - course), cos(courseRef - course));
eBeta = atan2(sin(beta - betaRef), cos(beta - betaRef));

c = cos(tire.steer);
sn = sin(tire.steer);
vLong = x(4) * s.speed - m.yWheel * yawRate;
vLat = x(5) * s.speed + m.xWheel * yawRate;
vx = max(c .* vLong + sn .* vLat, 0.55);
slipAngle = (-sn .* vLong + c .* vLat) ./ vx;
fz = max(tire.fz, 800);

vDot = min(max(aTanFF_SI + 1.8 * (vRef_SI - v), -3.5), 3.5);
wantLat = aLatFF_SI + v * min(max(1.15 * courseError, -0.65), 0.65);
latLimit = 0.992 * b.roadMu * 9.81;
wantLat = min(max(wantLat, -latLimit), latLimit);
yawAcc = yawAccFF_SI + 4.8 * (rRef_SI - yawRate) + 0.50 * eBeta;
yawAcc = min(max(yawAcc, -4.5), 4.5);
desired = [vDot; wantLat; yawAcc];

rot = [cos(beta) sin(beta); -sin(beta) cos(beta)];
roll = min(max(tire.rollingMoment, -15), 15);
drag = b.rollingCoefficient * b.mass_kg * 9.81 + b.aeroDrag_Npmps2 * x(4) * s.speed * abs(x(4) * s.speed);

lower = -0.94 * ones(4, 1);
upper = 3.20 * ones(4, 1);
if ~isfield(state, 'dwellSlip') || isempty(state.dwellSlip)
    state.dwellSlip = min(max(tire.kappaInstant, lower), upper);
    state.dwellCount = 0;
end
previous = state.dwellSlip;
decay = min(1, state.dwellCount / 10);
fxBias = decay * min(max(tire.fxOffset, -380), 380);
fyBias = decay * min(max(tire.fyOffset, -500), 500);

opts = optimoptions('lsqnonlin', 'Display', 'off', 'MaxIterations', 12, ...
    'FunctionTolerance', 1e-4, 'StepTolerance', 2e-3);
[z, score] = lsqnonlin(@residual, previous, lower, upper, opts);
if score > 0.40 && (state.dwellCount < 5 || mod(state.dwellCount, 12) == 0)
    if betaRef <= 0
        diagSeed = [-0.85; 2.30; 2.30; -0.15];
        altSeed  = [ 2.30; -0.85; -0.15; 2.30];
    else
        diagSeed = [ 2.30; -0.85; -0.15; 2.30];
        altSeed  = [-0.85; 2.30; 2.30; -0.15];
    end
    starts = [diagSeed, altSeed, [0.6; 0.6; -0.4; -0.4], [-0.4; -0.4; 0.6; 0.6], zeros(4,1)];
    for j = 1:size(starts, 2)
        [cand, test] = lsqnonlin(@residual, starts(:, j), lower, upper, opts);
        if test < 0.75 * score
            score = test;
            z = cand;
        end
    end
end
state.dwellSlip = z;
state.dwellCount = state.dwellCount + 1;

[~, motor] = evaluate(z);
omegaGoal = vx .* (1 + z) ./ tire.radius;
omegaError = min(max(omegaGoal - tire.omega, -25), 25);
wheelCommand = motor + 8.0 * omegaError;
targetCommand = wheelCommand / s.torque;

    function e = residual(zVal)
        [a, motorVal, cap] = evaluate(zVal);
        excess = max(abs(motorVal) - cap, 0);
        e = [(a - desired) .* [1.0; 1.15; yawPriority]; 0.14 * (zVal - previous); excess / 100];
    end

    function [through, motorVal, cap] = evaluate(zVal)
        [fx, fy] = carsim_tire_force_map(zVal, slipAngle, fz, m);
        fx = fx + fxBias;
        fy = fy + fyBias;
        fxBody = c .* fx - sn .* fy;
        fyBody = sn .* fx + c .* fy;
        moment = sum(m.xWheel .* fyBody - m.yWheel .* fxBody + tire.mz);
        acc = rot * [sum(fxBody) - drag; sum(fyBody)] / b.mass_kg;
        through = [acc; moment / b.yawInertia_kgm2];
        motorVal = tire.radius .* fx - roll;
        rpm = vx .* (1 + zVal) ./ tire.radius * (30 / pi);
        cap = interp1(b.motorCurve(:, 1), b.motorCurve(:, 2), min(max(rpm, 0), b.motorCurve(end, 1)));
    end
end
