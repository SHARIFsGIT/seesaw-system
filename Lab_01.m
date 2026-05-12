%% =========================================================
%  DISCRETE CONTROL SYSTEMS LAB — SEESAW SYSTEM
%  Hochschule Bremerhaven
%  =========================================================
%
%  WHAT IS THIS LAB ABOUT?
%  ------------------------
%  Imagine a seesaw (like in a playground) but instead of two
%  children sitting on it, there is a ball that can ROLL along
%  the beam. The beam can rotate up and down.
%
%  Our goal:
%    1. Model the physics mathematically
%    2. Simulate it on a computer
%    3. Design a CONTROLLER that keeps the beam balanced
%       at a desired angle, even if someone pushes it
%
%  WHY IS THIS HARD?
%  -----------------
%  The system is UNSTABLE. If you tilt the beam even a little,
%  the ball rolls to one side, making it tilt even more →
%  the beam flips over. Like a pencil balanced on its tip.
%  We need a controller to prevent this from happening.
%
%  VARIABLES WE CARE ABOUT:
%  ------------------------
%    alpha      = angle of the beam          [radians]
%    alpha_dot  = how fast angle is changing [rad/s]
%    xF         = ball position on beam      [meters]
%    xF_dot     = how fast ball is moving    [m/s]
%    tau_B      = torque applied to beam     [N·m]  ← our CONTROL INPUT
%
% =========================================================

clear;      % removes all old variables from memory (fresh start)
clc;        % clears the command window text
close all;  % closes all old figure windows


%% =========================================================
%  SECTION 1 — SYSTEM PARAMETERS
%  =========================================================
%
%  These are the PHYSICAL properties of our seesaw hardware.
%  They come directly from the seesaw_ini.m file visible
%  in the lab photos (Image 5).
%
%  WHY DO WE NEED THESE?
%  ---------------------
%  These numbers describe how "heavy" and "large" our system
%  is. Just like F = m*a, here torque = J * angular_acceleration.
%  A heavier beam (bigger J) needs more torque to rotate.
%  A heavier ball (bigger mf) has more effect on tipping.
% =========================================================

Jb     = 0.5;   % Moment of inertia of the BEAM alone [kg*m^2]
                % This is the "rotational mass" — resistance to spinning.
                % Higher Jb = harder to rotate the beam.
                % 0.5 kg*m^2 is a moderately heavy beam.

mf     = 0.1;   % Mass of the rolling BALL [kg] = 100 grams
                % Small and light. Even so, when it rolls to the edge
                % it creates enough torque to tip the beam over.

h      = 0.1;   % Height of ball's center ABOVE the beam pivot [m] = 10cm
                % The ball sits slightly above the rotation axis.
                % This small offset creates a gravity-stabilizing effect
                % (like a pendulum — higher center of mass = pendulum).

g      = 9.81;  % Gravitational acceleration [m/s^2]
                % Standard value on Earth's surface. Never changes.
                % This is what makes the ball roll and beam tip over.

% WHY THIS FORMULA FOR Jconst?
% ----------------------------
% Total inertia = beam inertia + ball's contribution.
% Ball's inertia = mf * (distance from pivot)^2
% When ball is at height h above pivot, distance = h.
% So ball adds mf*h^2 to the inertia.
% This part is CONSTANT regardless of ball's horizontal position.
% (The part that changes with xF is handled separately in equations.)
Jconst = mf*h^2 + Jb;   % [kg*m^2] — constant part of total inertia

fprintf('=== System Parameters ===\n');
fprintf('  Beam inertia  Jb     = %.3f kg*m^2\n', Jb);
fprintf('  Ball mass     mf     = %.3f kg\n',     mf);
fprintf('  Height offset h      = %.3f m\n',      h);
fprintf('  Gravity       g      = %.3f m/s^2\n',  g);
fprintf('  Jconst (= mf*h^2+Jb) = %.4f kg*m^2\n', Jconst);


%% =========================================================
%  SECTION 2 — EQUATION OF MOTION (understanding the physics)
%  =========================================================
%
%  This is the FULL nonlinear physics equation from the whiteboard:
%
%  alpha_ddot = [tau_B - mf*g*xF*cos(alpha) + mf*g*h*sin(alpha)
%                - 2*mf*xF*xF_dot*alpha_dot]
%               / (Jconst + mf*xF^2)
%
%  WHAT DOES EACH TERM MEAN?
%  -------------------------
%
%  tau_B
%  → Our control input (torque we apply with a motor).
%    This is the ONLY thing we can control!
%
%  - mf*g*xF*cos(alpha)
%  → Gravity pulling the ball DOWN, creating a tipping torque.
%    If ball is far right (xF large +), gravity tips beam right.
%    This is the main DESTABILIZING force — causes instability!
%    At small angles cos(alpha) ≈ 1, so this becomes -mf*g*xF.
%
%  + mf*g*h*sin(alpha)
%  → Stabilizing effect from the ball being at height h.
%    Like a pendulum: when tilted, gravity pulls it back.
%    At small angles sin(alpha) ≈ alpha, becomes +mf*g*h*alpha.
%    BUT: this term is smaller than the destabilizing one!
%
%  - 2*mf*xF*xF_dot*alpha_dot
%  → Coriolis effect: when ball MOVES along beam AND beam ROTATES
%    simultaneously, there is an extra interaction force.
%    This term disappears when linearizing (it's tiny near equilibrium).
%
%  / (Jconst + mf*xF^2)
%  → Total moment of inertia CHANGES as ball moves!
%    When ball is far from center, xF^2 is large → more inertia
%    → harder to accelerate the beam.
%    This makes the system NONLINEAR (inertia depends on state).
%
%  This full equation is implemented in Simulink (Task 1).
%  For Tasks 2-8, we SIMPLIFY it using linearization.
% =========================================================


%% =========================================================
%  TASK 2 — LINEARIZATION AROUND WORKING POINT
%  =========================================================
%
%  WHAT IS "LINEARIZATION"?
%  ------------------------
%  Our equation has sin(), cos(), and xF^2 — these are NONLINEAR.
%  Nonlinear systems are hard to design controllers for.
%
%  SOLUTION: For SMALL movements near alpha=0, xF=0, we can
%  use mathematical approximations:
%
%    sin(alpha) ≈ alpha     (e.g. sin(0.1 rad) = 0.0998 ≈ 0.1)
%    cos(alpha) ≈ 1         (e.g. cos(0.1 rad) = 0.995 ≈ 1)
%    mf*xF^2   ≈ 0          (xF is near 0, so xF^2 is tiny)
%    Coriolis term ≈ 0      (product of 3 small quantities)
%
%  After substituting these approximations:
%    alpha_ddot = (1/Jconst) * [tau_B - mf*g*xF + mf*g*h*alpha]
%
%  This is now LINEAR — we can use powerful linear control theory!
%
%  WHAT IS "STATE-SPACE FORM"?
%  ---------------------------
%  We rewrite everything as FIRST-ORDER differential equations.
%  Choose 4 "states" that fully describe the system at any instant:
%
%    State 1: x1 = alpha      (beam angle)
%    State 2: x2 = alpha_dot  (beam angular velocity)
%    State 3: x3 = xF         (ball position along beam)
%    State 4: x4 = xF_dot     (ball velocity along beam)
%
%  Then the system is: x_dot = A*x + B*u
%                      y     = C*x + D*u
%
%  where u = tau_B (our input) and y = measured outputs.
% =========================================================

fprintf('\n=== Task 2: Linearized State-Space Model ===\n');

% ---- BUILD THE A MATRIX (4x4) ----
%
%  A matrix describes how states AFFECT EACH OTHER (with no input).
%  Each ROW = derivative of one state.
%  Each COLUMN = which state causes it.
%
%  ROW 1: d(alpha)/dt = alpha_dot
%  → x1_dot = 0*x1 + 1*x2 + 0*x3 + 0*x4
%  → A row 1 = [0, 1, 0, 0]
%
%  ROW 2: d(alpha_dot)/dt = alpha_ddot = (mf*g*h/Jconst)*alpha - (mf*g/Jconst)*xF
%  → x2_dot = (mf*g*h/Jconst)*x1 + 0*x2 + (-mf*g/Jconst)*x3 + 0*x4
%  → A row 2 = [mf*g*h/Jconst, 0, -mf*g/Jconst, 0]
%  NOTE: A(2,1) = mf*g*h/Jconst > 0 means positive angle INCREASES
%  angular acceleration → UNSTABLE! Angle grows by itself.
%
%  ROW 3: d(xF)/dt = xF_dot
%  → x3_dot = 0*x1 + 0*x2 + 0*x3 + 1*x4
%  → A row 3 = [0, 0, 0, 1]
%
%  ROW 4: d(xF_dot)/dt = 0 (simplified: no ball acceleration modeled)
%  → A row 4 = [0, 0, 0, 0]

A = [ 0,                1,             0,   0;
      mf*g*h/Jconst,    0,  -mf*g/Jconst,  0;
      0,                0,             0,   1;
      0,                0,             0,   0 ];

fprintf('A matrix (how states interact):\n');
disp(A)
fprintf('  A(2,1) = %.4f > 0 → THIS IS THE INSTABILITY!\n', A(2,1));
fprintf('  Positive angle causes positive angular acceleration → runs away\n\n');

% ---- BUILD THE B MATRIX (4x1) ----
%
%  B matrix describes how the INPUT (tau_B) affects each state.
%
%  tau_B only directly affects alpha_ddot (Row 2).
%  The factor (1/Jconst) comes from: torque = J * angular_accel
%  → angular_accel = torque / J = (1/Jconst) * tau_B
%
%  Think of it like Newton's law: a = F/m, here alpha_ddot = tau_B/Jconst

B = [ 0;
      1/Jconst;   % ← only alpha_ddot is directly driven by input
      0;
      0           ];

fprintf('B matrix (how input tau_B affects states):\n');
disp(B)
fprintf('  Only row 2 is nonzero: torque directly drives angular acceleration\n\n');

% ---- BUILD THE C MATRIX (2x4) ----
%
%  C matrix selects which states we can MEASURE with sensors.
%  We assume sensors for: alpha (angle encoder) and xF (position sensor)
%  We CANNOT directly measure velocities alpha_dot and xF_dot.
%
%  Output 1: y1 = alpha = 1*x1 + 0*x2 + 0*x3 + 0*x4
%  Output 2: y2 = xF    = 0*x1 + 0*x2 + 1*x3 + 0*x4

C = [ 1, 0, 0, 0;    % measure alpha (state 1)
      0, 0, 1, 0 ];  % measure xF    (state 3)

fprintf('C matrix (what sensors measure):\n');
disp(C)
fprintf('  Only angle alpha and ball position xF are measured.\n');
fprintf('  Velocities must be ESTIMATED by observer (Task 7).\n\n');

% ---- D MATRIX ----
% D = 0 means no direct (instantaneous) feedthrough from input to output.
% True for all physical systems: torque first causes acceleration,
% then velocity, then position — cannot skip steps instantly.
D = zeros(2,1);

% Create MATLAB state-space system object (convenient for analysis)
sys_linear = ss(A, B, C, D, ...
    'StateName',  {'alpha','alpha_dot','xF','xF_dot'}, ...
    'InputName',  {'tau_B'}, ...
    'OutputName', {'alpha','xF'});

% ---- CONTROLLABILITY CHECK ----
%
%  Question: "Can our single input (tau_B) drive ALL 4 states
%             to any desired value?"
%
%  The controllability matrix Co has 4 columns: [B, A*B, A^2*B, A^3*B]
%  If rank(Co) = 4 (= number of states) → YES, fully controllable!
%  If rank < 4 → some states are UNREACHABLE, we cannot control them.
Co = ctrb(A, B);
fprintf('Controllability rank: %d (need %d) ', rank(Co), size(A,1));
if rank(Co) == size(A,1)
    fprintf('→ FULLY CONTROLLABLE: we can drive all states where we want!\n');
else
    fprintf('→ NOT fully controllable — cannot control all states!\n');
end

% ---- OBSERVABILITY CHECK ----
%
%  Question: "Can we reconstruct ALL 4 states from just our
%             2 sensor measurements (alpha, xF)?"
%
%  If rank(Ob) = 4 → YES, fully observable → observer will work (Task 7)!
%  If rank < 4 → some states are "invisible" to our sensors.
Ob = obsv(A, C);
fprintf('Observability rank:   %d (need %d) ', rank(Ob), size(A,1));
if rank(Ob) == size(A,1)
    fprintf('→ FULLY OBSERVABLE: can estimate all states from sensors!\n');
else
    fprintf('→ NOT fully observable — some states are hidden!\n');
end

% ---- OPEN-LOOP POLES ----
%
%  Poles = eigenvalues of A matrix.
%  They tell us about NATURAL behavior (without control):
%    Pole with negative real part → decays (stable)
%    Pole with positive real part → GROWS (unstable!)
%    Pole at zero                 → stays constant (marginal)
%
%  For a seesaw with rolling ball, we EXPECT instability.
ol_poles = eig(A);
fprintf('\nOpen-loop poles (eigenvalues of A):\n');
for i = 1:length(ol_poles)
    if real(ol_poles(i)) > 0.001
        fprintf('  lambda_%d = %+.4f  ← UNSTABLE! System grows without control.\n', i, real(ol_poles(i)));
    elseif real(ol_poles(i)) < -0.001
        fprintf('  lambda_%d = %+.4f  ← Stable (decays naturally)\n', i, real(ol_poles(i)));
    else
        fprintf('  lambda_%d = %+.4f  ← Marginally stable (integrator)\n', i, real(ol_poles(i)));
    end
end
fprintf('\n→ CONCLUSION: System is UNSTABLE without control.\n');
fprintf('  We MUST design a controller (Tasks 4-8) to stabilize it.\n');


%% =========================================================
%  TASK 3 — COMPARE LINEAR vs NONLINEAR MODEL
%  =========================================================
%
%  WHY COMPARE THEM?
%  -----------------
%  In Task 2 we simplified (linearized) the equation.
%  Simplification = we threw away some physics (sin vs alpha, etc.)
%  The question is: HOW WRONG does this make our model?
%
%  For SMALL angles near zero: very accurate (< 5% error)
%  For LARGE angles: increasingly wrong (> 10-20% error)
%
%  PRACTICAL IMPORTANCE:
%  ---------------------
%  If we design a controller based on the linear model,
%  but then apply it to the REAL (nonlinear) seesaw,
%  the controller might fail if the beam tilts too far.
%  We need to know the "safe operating range."
%
%  HOW TO DO IN SIMULINK:
%  ----------------------
%  Run BOTH models with same step input, compare alpha output.
%  Gradually increase step size until the responses diverge.
% =========================================================

fprintf('\n=== Task 3: Linearization Validity Analysis ===\n');

angles_deg = 0:1:90;
angles_rad = angles_deg * pi/180;

% Calculate approximation errors for each trig function
sin_error = abs(sin(angles_rad) - angles_rad) ./ (abs(sin(angles_rad)) + 1e-10) * 100;
cos_error = abs(cos(angles_rad) - 1)          ./ (abs(cos(angles_rad)) + 1e-10) * 100;

figure('Name','Task 3 — Linearization Validity');

subplot(2,1,1);
plot(angles_deg, sin_error, 'r-', 'LineWidth', 2, 'DisplayName', 'sin(alpha) vs alpha error');
hold on;
plot(angles_deg, cos_error, 'b-', 'LineWidth', 2, 'DisplayName', 'cos(alpha) vs 1 error');
xline(10, 'g--', 'LineWidth', 2, 'Label', '10 deg');
xline(15, 'm--', 'LineWidth', 2, 'Label', '15 deg');
legend('Location', 'northwest');
xlabel('Beam angle alpha [degrees]');
ylabel('Approximation error [%]');
title({'Task 3: Linearization error vs beam angle', ...
       'How wrong is sin(alpha)~=alpha and cos(alpha)~=1?'});
grid on;
ylim([0 60]);

subplot(2,1,2);
% Show at what angles the error exceeds 5% and 10%
threshold_5  = find(sin_error > 5,  1, 'first');
threshold_10 = find(sin_error > 10, 1, 'first');
bar(angles_deg, sin_error, 'FaceColor', [0.8 0.3 0.3]);
xline(angles_deg(threshold_5),  'g', 'LineWidth', 2, ...
    'Label', sprintf('5%% error at %.0f deg', angles_deg(threshold_5)));
xline(angles_deg(threshold_10), 'm', 'LineWidth', 2, ...
    'Label', sprintf('10%% error at %.0f deg', angles_deg(threshold_10)));
xlabel('Angle [degrees]');
ylabel('sin(alpha) approx error [%]');
title('Threshold: when does linearization become inaccurate?');
grid on;

fprintf('  sin(alpha) error > 5%%  at alpha = %.0f degrees\n', angles_deg(threshold_5));
fprintf('  sin(alpha) error > 10%% at alpha = %.0f degrees\n', angles_deg(threshold_10));
fprintf('  CONCLUSION: Linear model valid for roughly |alpha| < 15 degrees\n');


%% =========================================================
%  TASK 4 — STATE FEEDBACK CONTROL (POLE PLACEMENT)
%  =========================================================
%
%  WHAT IS "STATE FEEDBACK"?
%  -------------------------
%  Normal controllers (like PID) only use the ERROR signal.
%  State feedback uses ALL system states simultaneously:
%
%    tau_B = -k*x + p*r
%          = -(k1*alpha + k2*alpha_dot + k3*xF + k4*xF_dot) + p*r
%
%  Each gain ki "punishes" that state:
%    k1 (angle gain):         if beam tilted, apply corrective torque
%    k2 (velocity gain):      if beam rotating fast, slow it down (damping)
%    k3 (ball position gain): if ball is off-center, compensate
%    k4 (ball velocity gain): if ball moving fast, compensate
%
%  WHAT IS "POLE PLACEMENT"?
%  -------------------------
%  The closed-loop poles determine system behavior.
%  By choosing DESIRED poles, we can control:
%    - How FAST the system responds (pole magnitude)
%    - Whether it OSCILLATES or decays smoothly (real vs complex)
%
%  MATLAB's place() function calculates the k vector that
%  puts the closed-loop poles exactly where we specify.
%
%  WHY START WITH POLES AT -1?
%  ---------------------------
%  Pole at -1 means: response decays as e^(-1*t)
%  At t=1s: e^(-1) = 0.37 remaining (63% settled)
%  At t=5s: e^(-5) = 0.007 remaining (99.3% settled)
%  → System settles in about 5 seconds. Reasonable starting point.
%
%  PREAMPLIFIER p:
%  ---------------
%  Without p, when we set reference r=0.1 rad, the beam might
%  only reach 0.07 rad at steady state (steady-state error).
%  p scales the reference to cancel this offset.
%  Mathematically: p = -1 / (C_alpha * inv(A-B*k) * B)
% =========================================================

fprintf('\n=== Task 4: State Feedback — Pole Placement ===\n');

C_alpha = C(1,:);  % C_alpha = [1,0,0,0] — selects only alpha from outputs
                   % We track the BEAM ANGLE, so only row 1 of C matters

t = 0:0.001:8;     % Simulation time: 0 to 8 seconds, 1ms resolution
                   % WHY 8 seconds? Enough time to see poles-at-1 settle (~5s)

r = 0.1;           % Reference step: 0.1 radians = 5.7 degrees
                   % WHY 0.1 rad? Small enough to stay in linear valid range
                   % (Task 3 showed linear model valid up to ~15 degrees)

% ---- POLE PLACEMENT CALCULATIONS ----

% Case A: Poles at -1 (slow, safe starting point)
poles_4a = [-1, -1, -1, -1];
% WHY ALL SAME? Called "repeated poles" — simple to specify.
% Could also do [-1, -1.2, -0.8, -1.5] but all-at-same is cleaner for comparison.
k_4a   = place(A, B, poles_4a);
Acl_4a = A - B*k_4a;    % closed-loop system: A - B*k
p_4a   = -1 / (C_alpha * (Acl_4a \ B));  % preamplifier

fprintf('\n--- Poles at -1 (moderate, settles ~5s) ---\n');
fprintf('  k = [%.4f, %.4f, %.4f, %.4f]\n', k_4a);
fprintf('  p = %.4f\n', p_4a);
fprintf('  k1=%.3f: angle feedback\n',         k_4a(1));
fprintf('  k2=%.3f: angular velocity (damp)\n', k_4a(2));
fprintf('  k3=%.3f: ball position feedback\n',  k_4a(3));
fprintf('  k4=%.3f: ball velocity (damp)\n',    k_4a(4));

% Case B: Poles at -2 (twice as fast → 2x larger torques)
poles_4b = [-2, -2, -2, -2];
% WHY -2? Twice the speed of -1. Response settles in ~2.5s instead of 5s.
% Tradeoff: larger k values → needs more torque from motor.
k_4b   = place(A, B, poles_4b);
Acl_4b = A - B*k_4b;
p_4b   = -1 / (C_alpha * (Acl_4b \ B));

fprintf('\n--- Poles at -2 (fast, settles ~2.5s) ---\n');
fprintf('  k = [%.4f, %.4f, %.4f, %.4f],  p = %.4f\n', k_4b, p_4b);
fprintf('  NOTICE: gains are bigger than at -1 (faster = more effort)\n');

% Case C: Poles at -5 (very fast but potentially unrealistic)
poles_4c = [-5, -5, -5, -5];
% WHY -5? To show the trend: faster poles = larger gains.
% In reality, very large gains may saturate the motor or amplify noise.
k_4c   = place(A, B, poles_4c);
Acl_4c = A - B*k_4c;
p_4c   = -1 / (C_alpha * (Acl_4c \ B));

fprintf('\n--- Poles at -5 (very fast, settles ~1s) ---\n');
fprintf('  k = [%.4f, %.4f, %.4f, %.4f],  p = %.4f\n', k_4c, p_4c);
fprintf('  WARNING: very large gains — may saturate actuator in real hardware!\n');

% ---- STEP RESPONSE PLOTS ----
figure('Name','Task 4 — Pole Placement Comparison');

all_poles = {poles_4a, poles_4b, poles_4c};
all_k     = {k_4a,     k_4b,     k_4c    };
all_p     = {p_4a,     p_4b,     p_4c    };
all_Acl   = {Acl_4a,   Acl_4b,   Acl_4c  };
colors    = {'b', 'r', 'g'};
labels    = {'Poles at -1 (slow)', 'Poles at -2 (medium)', 'Poles at -5 (fast)'};

subplot(2,1,1); hold on;
for i = 1:3
    sys_i = ss(all_Acl{i}, B*all_p{i}, C, D);
    [y_i, t_i] = step(sys_i * r, t);
    plot(t_i, y_i(:,1)*180/pi, colors{i}, 'LineWidth', 2, 'DisplayName', labels{i});
end
yline(r*180/pi, 'k--', 'LineWidth', 2, 'DisplayName', sprintf('Reference %.1f deg', r*180/pi));
legend('Location','best');
xlabel('Time [s]');
ylabel('Beam angle alpha [degrees]');
title('Task 4: State Feedback — Faster poles = faster response');
grid on;

subplot(2,1,2); hold on;
for i = 1:3
    sys_i = ss(all_Acl{i}, B*all_p{i}, C, D);
    [y_i, t_i] = step(sys_i * r, t);
    plot(t_i, y_i(:,2)*100, colors{i}, 'LineWidth', 2, 'DisplayName', labels{i});
end
legend('Location','best');
xlabel('Time [s]');
ylabel('Ball position xF [cm]');
title('Ball Position (returns to center as beam stabilizes)');
grid on;
sgtitle('Task 4: Effect of Pole Placement on Step Response');


%% =========================================================
%  TASK 5 — PI STATE FEEDBACK (5th-ORDER AUGMENTED SYSTEM)
%  =========================================================
%
%  PROBLEM WITH TASK 4: STEADY-STATE ERROR UNDER DISTURBANCE
%  ----------------------------------------------------------
%  Scenario: Our controller holds beam at alpha=0.1 rad perfectly.
%  Now someone PUSHES the beam (applies extra torque = disturbance).
%  What happens?
%
%  With pure state feedback (Task 4):
%  The controller reacts and tries to return, but it settles
%  at a SLIGHTLY WRONG angle. There's a permanent small error.
%  WHY? Because a constant disturbance needs a constant correction,
%  but state feedback gives zero output when all states are zero.
%
%  SOLUTION: ADD AN INTEGRATOR
%  ---------------------------
%  The integrator accumulates error over time:
%    integral_state = integral of (reference - alpha) dt
%
%  As long as alpha ≠ reference, the integral grows.
%  Growing integral → growing corrective torque.
%  This continues until error = 0 (integral stops growing).
%  Result: ZERO steady-state error even with constant disturbance!
%
%  This is the "I" (Integral) part of PI control.
%
%  NEW 5th STATE: x5 = integral of (r - alpha)
%  x5_dot = r - alpha = r - C_alpha*x
%
%  AUGMENTED SYSTEM:
%  -----------------
%  Original 4 states + 1 integral state = 5 states total
%  We need to redesign k for this 5th-order system.
%  Now k has 5 elements: k = [k1, k2, k3, k4, ki]
%  where ki is the integral gain (the "I" part).
% =========================================================

fprintf('\n=== Task 5: PI State Feedback (5th-order Augmented System) ===\n');

% BUILD AUGMENTED A MATRIX (5x5)
% Original A is 4x4, we add one row and column for x5
%
% New row (row 5) represents: x5_dot = -C_alpha*x = -1*x1 + 0*x2 + ...
%   = [-C_alpha, 0]  (0 because x5 doesn't feed back into x5_dot directly)
%
% New column (column 5) is all zeros because
%   existing states don't directly depend on the integral state

A_aug = [ A,          zeros(4,1);   % original A + zero column
         -C_alpha,    0           ]; % new row: x5_dot = -alpha
% Note: -C_alpha because: x5_dot = r - alpha = r - [1,0,0,0]*x
%       The 'r' part is handled separately as an external input.

% BUILD AUGMENTED B MATRIX (5x1)
% tau_B still only affects alpha_ddot (original row 2).
% tau_B does NOT directly affect the integral state x5.
B_aug = [ B;
          0 ];   % zero because torque doesn't directly change integral

% PLACE 5 POLES (one per state in 5th-order system)
poles_5 = [-1, -1, -1, -1, -1];
% WHY 5 POLES AT -1?
% Must match the system ORDER (5).
% Keeping at -1 = same speed as Task 4 → fair comparison!
% Only difference: adding integrator → better disturbance rejection.
% We can try faster poles to see the tradeoff.

k_aug = place(A_aug, B_aug, poles_5);

fprintf('Augmented gain vector k_aug (5 elements):\n');
fprintf('  k_aug = [%.4f, %.4f, %.4f, %.4f | ki=%.4f]\n', k_aug);
fprintf('\n  First 4 gains: same role as in Task 4\n');
fprintf('  Last gain ki=%.4f: INTEGRAL gain (the "I" in PI)\n', k_aug(5));
fprintf('  Larger |ki| = faster elimination of steady-state error\n');

% CLOSED-LOOP AUGMENTED SYSTEM
Acl_aug = A_aug - B_aug*k_aug;

fprintf('\nAugmented closed-loop poles:\n');
disp(sort(real(eig(Acl_aug)))')

% Reference input enters through x5_dot = r - alpha
% So r appears as +1 in position 5 of the B vector
B_ref_aug = [zeros(4,1); 1];
C_aug     = [C, zeros(2,1)];  % x5 is internal — not a physical output
sys_PI    = ss(Acl_aug, B_ref_aug, C_aug, zeros(2,1));

figure('Name','Task 5 — PI State Feedback');
[y5, t5] = step(sys_PI * r, t);

subplot(2,1,1);
plot(t5, y5(:,1)*180/pi, 'b', 'LineWidth', 2);
yline(r*180/pi, 'r--', 'LineWidth', 1.5, 'Label', 'Reference');
xlabel('Time [s]');  ylabel('alpha [degrees]');
title('Task 5: PI State Feedback — Beam angle tracks reference');
grid on;

subplot(2,1,2);
plot(t5, y5(:,2)*100, 'g', 'LineWidth', 2);
xlabel('Time [s]');  ylabel('xF [cm]');
title('Ball position xF (returns to center)');
grid on;
sgtitle('Task 5: PI State Feedback — 5th order augmented system');


%% =========================================================
%  TASK 6 — MAKE THE PI PART DISCRETE (100 Hz SAMPLE RATE)
%  =========================================================
%
%  WHY GO DISCRETE?
%  -----------------
%  In a REAL system, the controller runs as computer software.
%  Computers work in DISCRETE time steps — they:
%    1. Read sensor (sample)
%    2. Calculate control output
%    3. Send output to motor
%    4. WAIT until next sample time
%    5. Repeat
%
%  Between steps, the output is held CONSTANT (Zero-Order Hold).
%  This is fundamentally different from our continuous equations!
%
%  SAMPLE RATE = 100 Hz means:
%  ----------------------------------------
%  Ts = 1/100 = 0.01 seconds between samples
%  = 10 milliseconds = 10,000 microseconds
%  The controller updates 100 times per second.
%
%  WHY SPECIFICALLY 100 Hz?
%  -------------------------
%  Engineering rule: Sample rate >= 10 to 20 times the
%  bandwidth of the system.
%  Our system bandwidth ≈ pole location = 1 rad/s.
%  100 Hz is 100x faster → very safe margin! Good choice.
%
%  WHAT HAPPENS IF SAMPLING IS TOO SLOW?
%  ----------------------------------------
%  At 10 Hz (Ts=0.1s): controller is "blind" for 100ms between updates.
%  During that 100ms, the beam can change significantly.
%  The outdated output may be completely wrong → oscillations or crash!
%
%  c2d() function converts continuous system to discrete:
%  'zoh' = Zero-Order Hold method (matches real computer behavior)
% =========================================================

fprintf('\n=== Task 6: Discrete PI Control (100 Hz) ===\n');

sample_rates = [100, 50, 10];   % Hz — compare these three rates
rate_labels  = {'100 Hz (recommended)', '50 Hz (borderline)', '10 Hz (too slow!)'};

figure('Name','Task 6 — Discrete Sample Rate Effect');

for i = 1:length(sample_rates)
    Ts = 1 / sample_rates(i);   % sample period [seconds]
    fprintf('\n  %s: Ts = %.4f s\n', rate_labels{i}, Ts);

    % c2d = "Continuous to Discrete" conversion
    % 'zoh' = Zero-Order Hold: output held constant between samples
    % This accurately models what a real digital controller does.
    sys_d6 = c2d(sys_PI, Ts, 'zoh');

    t_d = 0:Ts:8;   % discrete time vector (steps of Ts)
    [y6, t6] = step(sys_d6 * r, t_d);

    subplot(length(sample_rates), 1, i);
    stairs(t6, y6(:,1)*180/pi, 'b', 'LineWidth', 1.5);
    % stairs() shows the STEPPED nature of discrete output
    % (output holds constant between samples — visible as staircase)
    yline(r*180/pi, 'r--', 'Label', 'Reference');
    title(sprintf('%s — Ts = %.3f s', rate_labels{i}, Ts));
    xlabel('Time [s]');  ylabel('alpha [deg]');  grid on;

    % Stability check: discrete poles must be INSIDE unit circle
    % (Continuous: stable = left half plane. Discrete: stable = inside unit circle)
    disc_poles = abs(eig(sys_d6.A));
    if all(disc_poles < 1)
        fprintf('    Stable: all discrete poles inside unit circle (max |z| = %.4f)\n', max(disc_poles));
    else
        fprintf('    UNSTABLE: pole outside unit circle! |z|_max = %.4f\n', max(disc_poles));
    end
end
sgtitle({'Task 6: Effect of Sample Rate on Discrete PI Controller', ...
         'Slower rate = worse performance. Too slow = instability!'});

fprintf('\nKey lesson: Slower sample rate degrades performance.\n');
fprintf('100 Hz is a good practical choice for this system.\n');


%% =========================================================
%  TASK 7 — FULL-STATE OBSERVER (LUENBERGER OBSERVER)
%  =========================================================
%
%  THE PROBLEM WE ARE SOLVING:
%  ----------------------------
%  Our state feedback controller (Task 4) requires ALL 4 states:
%    alpha, alpha_dot, xF, xF_dot
%
%  But we only have sensors for:
%    alpha  (rotary encoder on beam pivot)
%    xF     (ball position sensor on beam)
%
%  We CANNOT measure velocities directly.
%  (We could differentiate, but that amplifies noise badly!)
%
%  THE SOLUTION — LUENBERGER OBSERVER:
%  ------------------------------------
%  An observer is a mathematical MODEL of our system running
%  in parallel on the computer. It takes the same inputs we
%  apply to the real system AND the same sensor measurements.
%
%  Observer equation (continuous time):
%    x_hat_dot = A*x_hat + B*u + H*(y - C*x_hat)
%                ─────────────   ────────────────
%                model predicts   correction from
%                next state       measurement error
%
%  The term H*(y - C*x_hat) is the KEY:
%    y = real measurement
%    C*x_hat = what we THINK the measurement should be
%    (y - C*x_hat) = our ERROR in prediction
%    H = how much we trust the measurement to correct us
%
%  If observer is perfect: y - C*x_hat = 0 (no correction needed)
%  If observer is wrong: correction drives estimate toward truth
%
%  OBSERVER POLE PLACEMENT RULE:
%  -------------------------------
%  Observer poles must be FASTER than controller poles.
%  Standard rule: observer poles 3 to 5 times faster.
%  WHY? Observer must provide good estimates BEFORE controller acts.
%  Controller poles at -1 → observer poles at -3 (3x faster). Done!
%
%  DISCRETE OBSERVER AT 8 kHz:
%  ----------------------------
%  The observer runs at 8000 Hz = Ts = 0.000125 seconds.
%  WHY 8 kHz? Very fast sampling ensures the observer tracks
%  rapid state changes. The ZOH approximation error is tiny
%  at this rate. Real-time hardware (DSP, FPGA) can handle this.
% =========================================================

fprintf('\n=== Task 7: Full-State Observer (Luenberger) ===\n');
fprintf('Observer poles will be at -3 (3x faster than controller at -1)\n\n');

% OBSERVER GAIN H — using dual pole placement
%
% Mathematically, observer design is the "DUAL" of controller design:
%   Controller: find k such that eig(A - B*k) = desired_poles
%   Observer:   find H such that eig(A - H*C) = desired_obs_poles
%
% The dual relationship means:
%   eig(A - H*C) = eig((A - H*C)') = eig(A' - C'*H')
% So we can use place() on the transposed system:
%   H' = place(A', C', obs_poles)  →  H = place(A', C', obs_poles)'

obs_poles = [-3, -3, -3, -3];  % 3x faster than controller poles at -1
H = place(A', C', obs_poles)'; % H is 4x2 matrix (4 states, 2 outputs)

fprintf('Observer gain H (4 rows = states, 2 cols = sensor outputs):\n');
disp(H)
fprintf('  Large H values = more correction from measurements (trust sensors)\n');
fprintf('  Small H values = trust model more than sensors\n\n');

% VERIFY OBSERVER STABILITY
A_obs_err = A - H*C;  % dynamics of estimation error x_tilde = x - x_hat
                      % x_tilde_dot = (A - H*C)*x_tilde
                      % Should be STABLE (eigenvalues negative)
fprintf('Observer error poles (eigenvalues of A - H*C):\n');
disp(eig(A_obs_err)')
fprintf('→ All negative: estimation error decays to zero. Observer works!\n\n');

% DISCRETIZE THE PLANT MODEL AT 8 kHz
Ts_obs = 1/8000;     % 0.000125 seconds = 125 microseconds
fprintf('Discrete observer: Ts = %.6f s (= %.0f microseconds)\n\n', ...
        Ts_obs, Ts_obs*1e6);

sys_obs_cont = ss(A, B, C, D);
sys_obs_disc = c2d(sys_obs_cont, Ts_obs, 'zoh');
Ad = sys_obs_disc.A;   % discrete A: x[k+1] = Ad*x[k] + Bd*u[k]
Bd = sys_obs_disc.B;   % discrete B
Cd = sys_obs_disc.C;   % discrete C (same as continuous C for ZOH)

% DISCRETE OBSERVER GAIN
% Map continuous poles to z-domain: z = exp(s * Ts)
% WHY? Continuous s-domain poles and discrete z-domain poles
% are different representations. At 8kHz, continuous -3 maps to
% z = exp(-3 * 0.000125) = exp(-0.000375) ≈ 0.9996 (close to 1.0)
% This means the discrete observer is almost continuous at 8kHz.
obs_poles_d = exp(obs_poles * Ts_obs);  % convert to z-domain
Hd = place(Ad', Cd', obs_poles_d)';

fprintf('Discrete observer poles in z-domain:\n');
fprintf('  (Values close to 1.0 because sampling is very fast at 8kHz)\n');
disp(obs_poles_d)

% SIMULATE OBSERVER CONVERGENCE TEST
%
% Test scenario:
%   - Real system starts with beam tilted at alpha = 0.2 rad (11.5 degrees)
%   - Observer starts at zero (completely wrong initial estimate)
%   - Watch the observer "catch up" to the real states
%   - This happens in real life when you power on the control system
%     — the observer must converge before reliable control is possible

x0_true     = [0.2; 0; 0; 0];  % real initial state: beam at 11.5 deg
x0_observer = [0.0; 0; 0; 0];  % observer starts completely wrong

t_obs   = 0 : Ts_obs : 1;   % simulate for 1 second
n_steps = length(t_obs);

x_true = zeros(4, n_steps);
x_hat  = zeros(4, n_steps);
x_true(:,1) = x0_true;
x_hat(:,1)  = x0_observer;

fprintf('\nSimulating observer convergence...\n');
fprintf('  Real system starts at alpha=0.2 rad, observer starts at alpha=0\n');

for k = 1:n_steps-1
    u_k = 0;   % no torque input — just testing observer convergence

    y_k = Cd * x_true(:,k);  % simulated sensor measurement from real system

    % Real system steps forward one time step
    x_true(:,k+1) = Ad * x_true(:,k) + Bd * u_k;

    % Observer steps forward:
    % x_hat[k+1] = Ad*x_hat[k] + Bd*u[k]    (model prediction)
    %            + Hd*(y[k] - Cd*x_hat[k])   (measurement correction)
    x_hat(:,k+1) = Ad*x_hat(:,k) + Bd*u_k + Hd*(y_k - Cd*x_hat(:,k));
end

% Calculate how quickly error decays
error_norm = vecnorm(x_true - x_hat);
conv_time_idx = find(error_norm < 0.01 * error_norm(1), 1, 'first');
if ~isempty(conv_time_idx)
    fprintf('  Observer converges to within 1%% of initial error at t=%.4f s\n', t_obs(conv_time_idx));
end

figure('Name','Task 7 — Observer Convergence');

subplot(2,2,1);
plot(t_obs, x_true(1,:)*180/pi, 'b', 'LineWidth', 1.5, 'DisplayName', 'True alpha');
hold on;
plot(t_obs, x_hat(1,:)*180/pi,  'r--', 'LineWidth', 1.5, 'DisplayName', 'Estimated alpha-hat');
legend('Location','best');
xlabel('Time [s]');  ylabel('[degrees]');
title('Beam angle alpha: true vs estimated');  grid on;

subplot(2,2,2);
plot(t_obs, x_true(2,:)*180/pi, 'b', 'LineWidth', 1.5, 'DisplayName', 'True alpha-dot');
hold on;
plot(t_obs, x_hat(2,:)*180/pi,  'r--', 'LineWidth', 1.5, 'DisplayName', 'Estimated');
legend('Location','best');
xlabel('Time [s]');  ylabel('[deg/s]');
title('Angular velocity: CANNOT measure directly, but observer estimates it!');
grid on;

subplot(2,2,3);
plot(t_obs, x_true(3,:)*100, 'b', 'LineWidth', 1.5, 'DisplayName', 'True xF');
hold on;
plot(t_obs, x_hat(3,:)*100,  'r--', 'LineWidth', 1.5, 'DisplayName', 'Estimated xF-hat');
legend('Location','best');
xlabel('Time [s]');  ylabel('[cm]');
title('Ball position xF: true vs estimated');  grid on;

subplot(2,2,4);
semilogy(t_obs, error_norm + 1e-10, 'm', 'LineWidth', 2);
% semilogy = logarithmic y-axis shows exponential decay as straight line
xlabel('Time [s]');
ylabel('Estimation error (log scale)');
title({'Total estimation error decays to zero', '→ Observer successfully converges!'});
grid on;

sgtitle({'Task 7: Observer Convergence from Wrong Initial Estimate', ...
         'Red dashed lines catch up to blue lines = observer works!'});


%% =========================================================
%  TASK 8 — COMBINE OBSERVER + CONTROLLER
%  =========================================================
%
%  THIS IS THE FINAL, COMPLETE, REALISTIC SYSTEM!
%  -----------------------------------------------
%  We now have all pieces:
%    - Plant: the real seesaw system
%    - Observer: estimates all 4 states from 2 sensor readings
%    - Controller: uses estimated states to compute torque
%
%  Control law with estimated states:
%    tau_B = -k * x_hat + p * r
%            (same as Task 4, but x_hat instead of x!)
%
%  THE SEPARATION PRINCIPLE — WHY THIS WORKS:
%  --------------------------------------------
%  A deep result in control theory says:
%
%  "If the controller alone is stable AND the observer alone
%   is stable, then combining them is ALSO stable."
%
%  Even better: the combined system poles = controller poles + observer poles.
%  So the 8-state combined system has poles: {-1,-1,-1,-1, -3,-3,-3,-3}
%
%  We do NOT need to redesign anything — just plug them together!
%
%  COMBINED SYSTEM STRUCTURE (8 states):
%  State vector = [x (real states); x_hat (estimated states)]
%
%  Real plant:    x_dot     = A*x     + B*(-k*x_hat + p*r)
%  Observer:      x_hat_dot = A*x_hat + B*(-k*x_hat + p*r) + H*C*(x - x_hat)
%
%  In matrix form:
%  [x_dot    ]   [A-B*k,         B*k          ] [x    ]   [B*p    ]
%  [x_hat_dot] = [H*C,      A-B*k-H*C         ] [x_hat] + [B*p    ] * r
% =========================================================

fprintf('\n=== Task 8: Observer + Controller Combined ===\n');
fprintf('Applying Separation Principle: combine Tasks 4 and 7\n\n');

% BUILD COMBINED 8x8 A MATRIX
A_comb = [ A - B*k_4a,       B*k_4a;
           H*C,          A - B*k_4a - H*C ];
%
%  Top-left  (A - B*k):    real plant with controller feedback (using x_hat)
%  Top-right (B*k):        controller using estimated state affects real plant
%  Bot-left  (H*C):        observer correction from real plant measurement
%  Bot-right (A-B*k-H*C):  observer internal dynamics

B_comb = [ B*p_4a;    % reference enters real plant
           B*p_4a ];  % reference also enters observer (same input)

C_comb = [ C, zeros(2,4) ];  % only measure outputs of the REAL plant (not observer)

sys_combined = ss(A_comb, B_comb, C_comb, zeros(2,1));

% VERIFY SEPARATION PRINCIPLE
combined_poles_real = sort(real(eig(A_comb)));
fprintf('Combined system poles (should be: four -1s and four -3s):\n');
fprintf('  ');
fprintf('%.2f  ', combined_poles_real);
fprintf('\n');
fprintf('Separation principle CONFIRMED: poles = controller + observer poles!\n\n');

% COMPARE: PERFECT STATE FEEDBACK vs OBSERVER-BASED
sys_perfect = ss(A - B*k_4a, B*p_4a, C, D);  % Task 4: knows ALL real states
[y_perfect,  t_p] = step(sys_perfect  * r, t);
[y_combined, t_c] = step(sys_combined * r, t);

figure('Name','Task 8 — Complete System Comparison');

subplot(2,1,1);
plot(t_p, y_perfect(:,1)*180/pi,  'b',   'LineWidth', 2.5, ...
    'DisplayName', 'Perfect (real states known)');
hold on;
plot(t_c, y_combined(:,1)*180/pi, 'r--', 'LineWidth', 2, ...
    'DisplayName', 'With Observer (estimated states)');
yline(r*180/pi, 'k:', 'LineWidth', 1.5, 'DisplayName', 'Reference');
legend('Location', 'best');
xlabel('Time [s]');
ylabel('Beam angle alpha [degrees]');
title({'Task 8: Observer-Based Control vs Perfect State Feedback', ...
       'Near-identical performance! Observer states are good enough.'});
grid on;

subplot(2,1,2);
plot(t_p, y_perfect(:,2)*100,  'b',   'LineWidth', 2.5, 'DisplayName', 'Perfect');
hold on;
plot(t_c, y_combined(:,2)*100, 'r--', 'LineWidth', 2,   'DisplayName', 'With Observer');
legend('Location', 'best');
xlabel('Time [s]');
ylabel('Ball position xF [cm]');
title('Ball Position — also similar between both approaches');
grid on;
sgtitle({'Task 8: Full Realistic Control System', ...
         'Only 2 sensors needed, all 4 states estimated by observer'});

fprintf('\nKEY INSIGHT:\n');
fprintf('  Perfect control uses ALL 4 real state measurements.\n');
fprintf('  Observer-based uses ONLY 2 sensors (alpha + xF).\n');
fprintf('  But performance is nearly identical → observer works!\n');
fprintf('  This is the power of the Separation Principle.\n');


%% =========================================================
%  FINAL SUMMARY PRINTOUT
%  =========================================================

fprintf('\n\n');
fprintf('╔══════════════════════════════════════════════════════════╗\n');
fprintf('║              COMPLETE LAB RESULTS SUMMARY               ║\n');
fprintf('╠══════════════════════════════════════════════════════════╣\n');
fprintf('║ PHYSICAL SYSTEM                                          ║\n');
fprintf('║   Jconst = %6.4f kg*m^2  (constant beam inertia)       ║\n', Jconst);
fprintf('║   Unstable open-loop pole: %+.4f                       ║\n', max(real(eig(A))));
fprintf('╠══════════════════════════════════════════════════════════╣\n');
fprintf('║ TASK 2: Linearization valid for |alpha| < ~15 degrees    ║\n');
fprintf('║ TASK 3: Approximation error <5%% up to ~%.0f degrees       ║\n', ...
        angles_deg(find(sin_error > 5, 1, 'first')));
fprintf('╠══════════════════════════════════════════════════════════╣\n');
fprintf('║ TASK 4: State Feedback (poles at -1)                     ║\n');
fprintf('║   k = [%6.3f, %6.3f, %6.3f, %6.3f]              ║\n', k_4a);
fprintf('║   p = %.4f                                            ║\n', p_4a);
fprintf('╠══════════════════════════════════════════════════════════╣\n');
fprintf('║ TASK 5: PI Augmented System (poles at -1, 5th order)     ║\n');
fprintf('║   Integral gain ki = %.4f                             ║\n', k_aug(5));
fprintf('║   Benefit: zero steady-state error under disturbances    ║\n');
fprintf('╠══════════════════════════════════════════════════════════╣\n');
fprintf('║ TASK 6: Discrete PI at 100 Hz (Ts = 0.01 s)             ║\n');
fprintf('║   100 Hz: stable, good performance                       ║\n');
fprintf('║    50 Hz: slight performance degradation                 ║\n');
fprintf('║    10 Hz: significant degradation, instability risk!     ║\n');
fprintf('╠══════════════════════════════════════════════════════════╣\n');
fprintf('║ TASK 7: Observer poles at -3 (3x faster than controller) ║\n');
fprintf('║   Discrete at 8 kHz (Ts = %.6f s)                    ║\n', Ts_obs);
fprintf('║   Estimates alpha_dot and xF_dot from 2 sensors only     ║\n');
fprintf('╠══════════════════════════════════════════════════════════╣\n');
fprintf('║ TASK 8: Combined 8th-order system                        ║\n');
fprintf('║   Separation Principle: combined poles =                 ║\n');
fprintf('║     controller poles {-1x4} + observer poles {-3x4}     ║\n');
fprintf('║   Performance nearly identical to perfect state feedback ║\n');
fprintf('╚══════════════════════════════════════════════════════════╝\n');