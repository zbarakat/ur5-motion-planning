%% UR5 SPHERE CIRCLE GUI | PART 2 ALL-IN-ONE FILE
% Original UR5 using Peter Corke's Robotics Toolbox (same model as Part 1).
% Step 1: user enters latitude, longitude and circle radius in a GUI.
% Step 2: check that the circle is implementable (reach, joint limits,
%         singularities, sphere/table clearance, joint speed).
% Step 3: solve 181 IK poses with ikcon, verify them with FK.
% Step 4: animate the UR5 drawing the circle, optional 60-second MP4.
% One file only: run it by typing UR5_Sphere_GUI in the Command Window.
% Requires Peter Corke Robotics Toolbox, Optimization Toolbox, VideoWriter,
% MATLAB R2019b or newer (uifigure components).
% Units: meters, radians internally; GUI and results in mm / deg / deg/s.

function UR5_Sphere_GUI()

%% 1. SPHERE PARAMETERS (SAME AS PART 1)
app = struct();
app.c = [0.45; -0.05; 0.25];   % Sphere center (robot-base frame)
app.r = 0.12;                  % Sphere radius

%% 2. UR5 DH TABLE AND JOINT LIMITS (SAME AS mdl_ur5)
app.DH.d     = [0.089459, 0, 0, 0.10915, 0.09465, 0.0823];  % d_i (m)
app.DH.a     = [0, -0.42500, -0.39225, 0, 0, 0];            % a_i (m)
app.DH.alpha = [pi/2, 0, 0, pi/2, -pi/2, 0];                % alpha_i (rad)
app.qlim     = repmat(deg2rad([-360 360]),6,1);             % +/-360 deg on all joints
app.robot    = buildUR5(app.DH, app.qlim);                  % SerialLink used by ikcon/fkine/plot

%% 3. TRAJECTORY AND ANIMATION SETTINGS (SAME AS PART 1)
app.N     = 181;               % IK samples: 0,2,...,360 degrees around the circle
app.Tmove = 60;                % Seconds for one full circle
app.fps   = 15;                % MP4 playback frames per second

%% 4. IMPLEMENTABILITY THRESHOLDS (REPORT SECTION 8.3)
app.lim.rhoMin_mm  = 5;              % Smallest radius the GUI accepts
app.lim.rhoMax_mm  = 120;            % Largest radius = sphere radius (great circle)
app.lim.q5Min      = deg2rad(3);     % C3: wrist singularity margin, |q5| >= 3 deg
app.lim.q3Min      = deg2rad(5);     % C4: elbow singularity margin, |q3| >= 5 deg
app.lim.clearMin   = 0.020;          % C5: arm centre-line at least 20 mm from sphere
app.lim.floorZ     = 0.000;          % C6: elbow/wrist frames stay above table (z = 0)
app.lim.vMax       = 180;            % C7: UR5 max joint speed (deg/s)
app.lim.posTol_mm  = 1.0;            % FK position tolerance after ikcon
app.lim.oriTol_deg = 1.0;            % FK orientation tolerance after ikcon

% Export folder next to this file, same as Part 1.
scriptFolder = fileparts(mfilename('fullpath'));
app.saveFolder = fullfile(scriptFolder, 'UR5_Export');
app.lastCheck = [];                  % Result of the most recent passing check

%% 5. BUILD THE GUI WINDOW AND INPUT CONTROLS
fig = uifigure('Name', 'EEL4660 Part 2 - UR5 Sphere Circle GUI', ...
               'Position', [60 60 1180 700]);
pnl = uipanel(fig, 'Title', 'Circle definition', ...
              'Position', [10 10 360 680], 'FontWeight', 'bold');

% Preset test cases used in the report (Section 9).
uilabel(pnl, 'Text', 'Preset test case:', 'Position', [10 625 120 22]);
presets = {'Custom', ...
    'Case 1: small cap near top (70, 90, 30 mm)', ...
    'Case 2: side circle (20, -120, 90 mm)', ...
    'Case 3: underside, tool points up (-40, 120, 50 mm)', ...
    'Case 4: near-great circle (50, -120, 119 mm)', ...
    'Case 5: Part 1 circle (51.23, 61.39, 113.14 mm)', ...
    'Case 6 (should be REJECTED): far side (0, -10, 50 mm)'};
app.ui.preset = uidropdown(pnl, 'Items', presets, 'Position', [10 598 335 24], ...
    'ValueChangedFcn', @(~,~) onPreset(fig));

% Numeric fields with hard limits: MATLAB refuses values outside them.
uilabel(pnl, 'Text', 'Latitude (deg, -90 ... 90):', 'Position', [10 560 200 22]);
app.ui.lat = uieditfield(pnl, 'numeric', 'Limits', [-90 90], 'Value', 51.23, ...
    'Position', [230 560 115 22], 'ValueChangedFcn', @(~,~) onInputChanged(fig));

uilabel(pnl, 'Text', 'Longitude (deg, -180 ... 180):', 'Position', [10 525 210 22]);
app.ui.lon = uieditfield(pnl, 'numeric', 'Limits', [-180 180], 'Value', 61.39, ...
    'Position', [230 525 115 22], 'ValueChangedFcn', @(~,~) onInputChanged(fig));

uilabel(pnl, 'Text', sprintf('Circle radius (mm, %g ... %g):', ...
    app.lim.rhoMin_mm, app.lim.rhoMax_mm), 'Position', [10 490 210 22]);
app.ui.rho = uieditfield(pnl, 'numeric', ...
    'Limits', [app.lim.rhoMin_mm app.lim.rhoMax_mm], 'Value', 113.14, ...
    'Position', [230 490 115 22], 'ValueChangedFcn', @(~,~) onInputChanged(fig));

%% 6. BUILD THE GUI BUTTONS, STATUS BOX AND PLOTS
app.ui.btnCheck = uibutton(pnl, 'Text', '1. Check circle', ...
    'Position', [10 440 335 32], 'FontWeight', 'bold', ...
    'ButtonPushedFcn', @(~,~) onCheck(fig));
app.ui.btnDraw = uibutton(pnl, 'Text', '2. Draw circle (ikcon + animation)', ...
    'Position', [10 400 335 32], 'FontWeight', 'bold', 'Enable', 'off', ...
    'ButtonPushedFcn', @(~,~) onDraw(fig));      % Locked until a check passes
app.ui.btnMap = uibutton(pnl, 'Text', 'Show feasible map for this radius', ...
    'Position', [10 360 335 28], 'ButtonPushedFcn', @(~,~) onMap(fig));
app.ui.chkMP4 = uicheckbox(pnl, 'Text', 'Save MP4 + CSV + MAT (60 s, 15 fps)', ...
    'Position', [10 330 335 22], 'Value', false);

uilabel(pnl, 'Text', 'Status:', 'Position', [10 300 100 22], 'FontWeight', 'bold');
app.ui.status = uitextarea(pnl, 'Position', [10 10 335 290], 'Editable', 'off', ...
    'FontName', 'Consolas', 'Value', {'Enter a circle and press "1. Check circle".'});

app.ui.ax3   = uiaxes(fig, 'Position', [380 250 790 440]);   % 3-D preview
app.ui.axMap = uiaxes(fig, 'Position', [380 10 790 235]);    % Lat/lon feasibility map
title(app.ui.axMap, 'Feasibility map (press "Show feasible map")');
xlabel(app.ui.axMap, 'Longitude (deg)'); ylabel(app.ui.axMap, 'Latitude (deg)');

setappdata(fig, 'app', app);   % Store shared data on the figure
updatePreview(fig, []);
end


%% 7. GUI CALLBACK: LOAD A PRESET TEST CASE
function onPreset(fig)
app = getappdata(fig, 'app');
vals = [NaN NaN NaN; 70 90 30; 20 -120 90; -40 120 50; 50 -120 119; ...
        51.228 61.390 113.137; 0 -10 50];        % [lat lon radius_mm] per preset
k = find(strcmp(app.ui.preset.Items, app.ui.preset.Value));
if k > 1
    app.ui.lat.Value = vals(k,1);
    app.ui.lon.Value = vals(k,2);
    app.ui.rho.Value = vals(k,3);
end
setappdata(fig, 'app', app);
onInputChanged(fig);
end

%% 8. GUI CALLBACK: ANY INPUT CHANGED -> LOCK THE DRAW BUTTON
function onInputChanged(fig)
% The new circle must be checked again before it can be drawn. This is how
% the GUI guarantees only implementable circles are sent to the robot.
app = getappdata(fig, 'app');
app.lastCheck = [];
app.ui.btnDraw.Enable = 'off';
setappdata(fig, 'app', app);
setStatus(fig, {'Inputs changed - press "1. Check circle".'});
updatePreview(fig, []);
end

%% 9. GUI CALLBACK: CHECK IMPLEMENTABILITY OF THE CIRCLE
function onCheck(fig)
app = getappdata(fig, 'app');
[lat, lon, rho] = readInputs(app);
geo = circleGeometry(lat, lon, rho, app.c, app.r, app.N);
res = checkCircle(geo, app);

% Same style of console report as Part 1.
fprintf('\n--- STEP 2: IMPLEMENTABILITY CHECK ---\n');
fprintf('Latitude %.2f deg | Longitude %.2f deg | Radius %.2f mm\n', lat, lon, rho*1000);
fprintf('%s\n', res.msg{:});

if res.ok
    app.lastCheck = res;
    app.lastCheck.lat = lat; app.lastCheck.lon = lon; app.lastCheck.rho = rho;
    app.ui.btnDraw.Enable = 'on';                % Unlock drawing for THIS circle only
else
    app.lastCheck = [];
    app.ui.btnDraw.Enable = 'off';
end
setappdata(fig, 'app', app);
setStatus(fig, res.msg);
updatePreview(fig, res);
end

%% 10. GUI CALLBACK: SOLVE SEQUENTIALLY SEEDED IKCON, VERIFY, ANIMATE
function onDraw(fig)
app = getappdata(fig, 'app');
chk = app.lastCheck;
[lat, lon, rho] = readInputs(app);
if isempty(chk) || chk.lat ~= lat || chk.lon ~= lon || chk.rho ~= rho
    uialert(fig, 'Please run "1. Check circle" for the current inputs first.', 'Not checked');
    return                                       % Never draw an unchecked circle
end

geo = circleGeometry(lat, lon, rho, app.c, app.r, app.N);
dlg = uiprogressdlg(fig, 'Title', 'Solving inverse kinematics (ikcon)', ...
    'Message', 'Starting...', 'Cancelable', 'on');

robot = app.robot;
N = app.N;
Q = NaN(N,6);                  % Row k: joint angles for desired pose k
nReseed = 0;                   % Times ikcon had to be re-seeded
qSeed = chk.Q(1,:);            % FIRST seed: closed-form solution of chosen branch

fprintf('\n--- STEP 3: IKCON FOR %d POSES ---\n', N);
for k = 1:N
    if dlg.CancelRequested
        close(dlg); setStatus(fig, {'IK cancelled by user.'}); return
    end
    Tk = geo.T(:,:,k);
    qk = ikconQuiet(robot, Tk, qSeed);

    % If ikcon jumped to another IK branch or missed the pose, re-solve
    % from the closed-form solution of the chosen branch at this sample.
    if ~poseOK(robot, qk, Tk, app) || (k > 1 && max(abs(qk - Q(k-1,:))) > deg2rad(30))
        qk = ikconQuiet(robot, Tk, chk.Q(k,:));
        nReseed = nReseed + 1;
    end
    Q(k,:) = qk;
    qSeed = qk;                % NEXT IK solve begins from previous result
    dlg.Value = k/N;
    dlg.Message = sprintf('Pose %d of %d', k, N);
end
close(dlg);

ver = verifyTrajectory(Q, geo, app);
fprintf('\n--- STEP 3: FULL-CIRCLE IK CHECK ---\n');
fprintf('%s\n', ver.msg{:});
fprintf('ikcon re-seeds from chosen branch: %d\n', nReseed);

msg = [chk.msg(1:min(end,3)), {' ', '--- ikcon trajectory verification ---'}, ver.msg, ...
       {sprintf('ikcon re-seeds from chosen branch: %d', nReseed)}];
setStatus(fig, msg);
if ~ver.ok
    warning('The ikcon trajectory failed verification - animation not shown.');
    uialert(fig, 'The ikcon trajectory failed verification - animation not shown.', 'IK failed');
    return
end
try
    animateRobot(robot, Q, geo, app, app.ui.chkMP4.Value, lat, lon, rho);
catch ME
    % Errors inside GUI callbacks only print to the Command Window, so show
    % them in a pop-up too, with the line that failed.
    fprintf(2, '\n%s\n', getReport(ME, 'extended'));
    where = '';
    if ~isempty(ME.stack)
        where = sprintf('\n(in %s, line %d)', ME.stack(1).name, ME.stack(1).line);
    end
    uialert(fig, [ME.message where], 'Animation error');
end
end

%% 11. GUI CALLBACK: FEASIBILITY MAP OVER LATITUDE AND LONGITUDE
function onMap(fig)
% Coarser check (37 samples per circle) so the map is fast. The Check
% button always performs the full 181-sample check.
app = getappdata(fig, 'app');
[lat0, lon0, rho] = readInputs(app);
lats = -90:10:90;
lons = -180:10:180;
M = zeros(numel(lats), numel(lons));   % 1 = drawable, 0 = rejected
dlg = uiprogressdlg(fig, 'Title', 'Computing feasibility map', 'Cancelable', 'on');
for i = 1:numel(lats)
    for j = 1:numel(lons)
        geo = circleGeometry(lats(i), lons(j), rho, app.c, app.r, 37);
        res = checkCircle(geo, app);
        M(i,j) = res.ok;
    end
    dlg.Value = i/numel(lats);
    if dlg.CancelRequested, break; end
end
close(dlg);

ax = app.ui.axMap; cla(ax);
imagesc(ax, lons, lats, M); set(ax, 'YDir', 'normal'); hold(ax, 'on');
colormap(ax, [0.90 0.35 0.35; 0.35 0.75 0.40]); caxis(ax, [0 1]);
plot(ax, lon0, lat0, 'kp', 'MarkerSize', 14, 'MarkerFaceColor', 'y');   % Current input
xlim(ax, [-185 185]); ylim(ax, [-95 95]);
title(ax, sprintf(['Radius %.1f mm: green = drawable, red = not drawable ', ...
    '(%.0f%% of centres feasible); star = current input'], rho*1000, 100*mean(M(:))));
xlabel(ax, 'Longitude (deg)'); ylabel(ax, 'Latitude (deg)');
end


%% 12. GENERATE THE CARTESIAN PATH AND INWARD-FACING TOOL ORIENTATION
function geo = circleGeometry(lat, lon, rho, c, r, N)
% Same construction as Part 1, with the cutting-plane normal n taken as
% the radial direction of (lat, lon) and h = sqrt(r^2 - rho^2).
la = deg2rad(lat); lo = deg2rad(lon);
n  = [cos(la)*cos(lo); cos(la)*sin(lo); sin(la)];   % Unit radial direction = plane normal
h  = sqrt(max(r^2 - rho^2, 0));                     % Plane distance from sphere center
o  = c + h*n;                                       % Center of the circle

% Two perpendicular unit vectors in the cutting plane (Part 1 eqs. 8-9).
reference = [0;0;1];
if abs(dot(n,reference)) > 0.95
    reference = [0;1;0];       % Avoid reference parallel to n
end
e1 = cross(n,reference); e1 = e1/norm(e1);
e2 = cross(n,e1);

phi = linspace(0,2*pi,N);     % 0 to 360 degrees around the circle
T = zeros(4,4,N);             % Desired 4x4 tool transformations
P = zeros(N,3);               % Desired tool positions
for k = 1:N
    p = o + rho*(e1*cos(phi(k)) + e2*sin(phi(k)));  % Position on circle
    zTool = (c - p)/r;                              % Tool Z points toward sphere center
    xTool = -e1*sin(phi(k)) + e2*cos(phi(k));       % Circle tangent
    yTool = cross(zTool, xTool);
    T(:,:,k) = [xTool yTool zTool p; 0 0 0 1];
    P(k,:) = p';
end
geo = struct('lat',lat,'lon',lon,'rho',rho,'n',n,'h',h,'o',o,'e1',e1,'e2',e2, ...
             'phi',phi,'T',T,'P',P,'c',c,'r',r,'N',N, ...
             'ctr', c + r*n);                       % Circle centre ON the sphere
end

%% 13. CHECK ALL 8 IK BRANCHES AGAINST CONSTRAINTS C1-C7
function res = checkCircle(geo, app)
% A circle is implementable only if ONE closed-form IK branch satisfies
% every constraint at every pose. Staying on one branch = no joint jumps.
N  = geo.N;
L  = app.lim;
dt = app.Tmove/(N-1);                              % Seconds between samples
S  = NaN(N,6,8);                                   % Pose k, joint j, branch b
for k = 1:N
    S(k,:,:) = permute(ur5AnalyticIK(geo.T(:,:,k), app.DH), [3 2 1]);
end

nNoSol = sum(all(any(isnan(S),2),3));              % Poses with NO solution at all
names  = {'reach','joint limits','wrist (q5) singularity','elbow (q3) singularity', ...
          'link-sphere clearance','table (z>=0) clearance','joint speed'};
best = []; bestScore = -Inf;
for b = 1:8
    Qb = S(:,:,b);
    if any(isnan(Qb(:))), continue; end            % C1: branch misses a pose
    Qb = unwrap(Qb);                               % Continuous joint angles
    Qb = Qb - 2*pi*round((max(Qb)+min(Qb))/2/(2*pi));  % Centre each joint range

    m.q5   = rad2deg(asin(min(abs(sin(Qb(:,5))))));    % Closest wrist approach
    m.q3   = rad2deg(asin(min(abs(sin(Qb(:,3))))));    % Closest elbow approach
    m.spd  = rad2deg(max(max(abs(diff(Qb)))))/dt;     % Peak joint speed (deg/s)
    m.qmax = rad2deg(max(abs(Qb(:))));                 % Largest joint angle (deg)
    clr = zeros(N,1); zmn = zeros(N,1);
    for k = 1:N
        [clr(k), zmn(k)] = armClearance(Qb(k,:), app);
    end
    m.clear = min(clr); m.zmin = min(zmn);

    pass = [true, ...                              % C1 reach
            m.qmax <= 360, ...                     % C2 joint limits
            m.q5 >= rad2deg(L.q5Min), ...          % C3 wrist
            m.q3 >= rad2deg(L.q3Min), ...          % C4 elbow
            m.clear >= L.clearMin, ...             % C5 sphere clearance
            m.zmin >= L.floorZ, ...                % C6 table clearance
            m.spd <= L.vMax];                      % C7 joint speed
    % Prefer fully feasible branches, then fewest failures, then margins.
    score = 1000*all(pass) - 100*sum(~pass) + min(m.q5, m.q3) + 100*m.clear;
    if score > bestScore
        bestScore = score;
        best = struct('branch', b, 'Q', Qb, 'm', m, 'pass', pass);
    end
end

res.ok = ~isempty(best) && all(best.pass);
res.msg = {};
if isempty(best)
    res.msg = {'REJECTED: outside the reachable workspace.', ...
        sprintf('%d of %d poses have no UR5 IK solution,', nNoSol, N), ...
        'or no single IK branch reaches every pose.'};
    res.Q = []; return
end
res.Q = best.Q; res.branch = best.branch; res.m = best.m;
m = best.m;
if res.ok
    res.msg{end+1} = 'ACCEPTED: this circle can be drawn by the UR5.';
else
    res.msg{end+1} = 'REJECTED: circle is not implementable.';
    res.msg{end+1} = ['Failed: ' strjoin(names(~best.pass), ', ')];
end
res.msg = [res.msg, { ...
    sprintf('IK branch #%d (closed-form, shoulder/wrist/elbow)', best.branch), ...
    sprintf('min |q5| margin : %6.1f deg (need >= %.0f)', m.q5, rad2deg(L.q5Min)), ...
    sprintf('min |q3| margin : %6.1f deg (need >= %.0f)', m.q3, rad2deg(L.q3Min)), ...
    sprintf('arm-sphere gap  : %6.1f mm  (need >= %.0f)', 1000*m.clear, 1000*L.clearMin), ...
    sprintf('lowest elbow/wrist z: %5.1f mm (need >= 0)', 1000*m.zmin), ...
    sprintf('peak joint speed: %6.1f deg/s (limit %.0f)', m.spd, L.vMax), ...
    sprintf('largest |q|     : %6.1f deg (limit 360)', m.qmax)}];
end

%% 14. CLOSED-FORM UR5 INVERSE KINEMATICS (8 BRANCHES)
function sols = ur5AnalyticIK(T, DH)
% Returns an 8x6 matrix; row b = branch b, NaN where unreachable.
% Branch b = 4*s1 + 2*s5 + s3 + 1 (shoulder, wrist, elbow choices).
% Used ONLY to judge implementability and to seed ikcon; the drawn
% trajectory comes from Peter Corke's ikcon.
d = DH.d; a = DH.a;
sols = NaN(8,6);
p = T(1:3,4); R = T(1:3,1:3);
p5 = p - d(6)*R(:,3);                 % Origin of frame 5 (wrist)
rxy = hypot(p5(1), p5(2));
if rxy < d(4), return; end            % Inside the shoulder-offset cylinder
psi = atan2(p5(2), p5(1));
phi = acos(d(4)/rxy);
Ti = T \ eye(4);
for s1 = 0:1
    t1 = psi + (1-2*s1)*phi + pi/2;                       % Joint 1
    c5 = (p(1)*sin(t1) - p(2)*cos(t1) - d(4)) / d(6);
    if abs(c5) > 1, continue; end
    for s5 = 0:1
        t5 = (1-2*s5)*acos(c5);                           % Joint 5
        if abs(sin(t5)) < 1e-9
            t6 = 0;                                       % Wrist singular: q6 free
        else
            t6 = atan2((-Ti(2,1)*sin(t1) + Ti(2,2)*cos(t1))/sin(t5), ...
                       ( Ti(1,1)*sin(t1) - Ti(1,2)*cos(t1))/sin(t5));   % Joint 6
        end
        T14 = (dhA(1,t1,DH) \ T) / (dhA(5,t5,DH)*dhA(6,t6,DH));
        p13 = T14(1:3,4) - d(4)*T14(1:3,2);
        Lp  = norm(p13(1:2));
        c3  = (Lp^2 - a(2)^2 - a(3)^2) / (2*a(2)*a(3));
        if abs(c3) > 1, continue; end                     % Beyond arm reach
        for s3 = 0:1
            t3 = (1-2*s3)*acos(c3);                       % Joint 3 (elbow)
            t2 = -atan2(p13(2), -p13(1)) + asin(a(3)*sin(t3)/Lp);   % Joint 2
            T34 = (dhA(2,t2,DH)*dhA(3,t3,DH)) \ T14;
            t4 = atan2(T34(2,1), T34(1,1));               % Joint 4
            q = [t1 t2 t3 t4 t5 t6];
            sols(4*s1 + 2*s5 + s3 + 1, :) = mod(q + pi, 2*pi) - pi;
        end
    end
end
end

%% 15. STANDARD DH TRANSFORM AND FRAME ORIGINS
function A = dhA(i, th, DH)
% A_i = Rz(theta) Tz(d) Tx(a) Rx(alpha)  (Part 1 eq. 1)
ct = cos(th); st = sin(th); ca = cos(DH.alpha(i)); sa = sin(DH.alpha(i));
A = [ct, -st*ca,  st*sa, DH.a(i)*ct;
     st,  ct*ca, -ct*sa, DH.a(i)*st;
      0,     sa,     ca, DH.d(i);
      0,      0,      0, 1];
end

function O = frameOrigins(q, DH)
% Origins of frames 0..6 (7x3), used for collision and table checks.
T = eye(4); O = zeros(7,3);
for i = 1:6
    T = T*dhA(i, q(i), DH);
    O(i+1,:) = T(1:3,4)';
end
end

%% 16. ARM-TO-SPHERE AND ARM-TO-TABLE CLEARANCE
function [clr, zmin] = armClearance(q, app)
% clr : smallest distance from the arm centre-line (frame 0 -> frame 5)
%       to the sphere SURFACE. The last segment (frame 5 -> tool) is left
%       out because the tool is supposed to touch the sphere.
% zmin: lowest height of the elbow and wrist frames (2..6) above the table.
O = frameOrigins(q, app.DH);
clr = Inf;
for i = 1:5
    clr = min(clr, pointSegDist(app.c', O(i,:), O(i+1,:)) - app.r);
end
zmin = min(O(3:7,3));
end

function dist = pointSegDist(p, a, b)
% Shortest distance from point p to the line segment a-b.
ab = b - a;
t = 0;
if dot(ab,ab) > 0, t = max(0, min(1, dot(p - a, ab)/dot(ab, ab))); end
dist = norm(a + t*ab - p);
end

%% 17. LOAD UR5 AND IKCON WRAPPER
function robot = buildUR5(DH, qlim)
% Same kinematic model as Corke's mdl_ur5, built from the DH table so the
% GUI does not depend on a workspace script.
for i = 1:6
    L(i) = Revolute('d', DH.d(i), 'a', DH.a(i), 'alpha', DH.alpha(i), ...
                    'qlim', qlim(i,:)); %#ok<AGROW>
end
robot = SerialLink(L, 'name', 'UR5');
end

function q = ikconQuiet(robot, T, q0)
% Suppress repeated toolbox-internal 'exitflag_ = 5' messages (as Part 1).
% evalc captures text printed by ikcon; q is still returned.
q = []; %#ok<NASGU>
evalc('q = robot.ikcon(T, q0);');
q = q(:)';
end

%% 18. VERIFY SOLVED POSES AGAINST FK AND JOINT LIMITS
function ok = poseOK(robot, q, Td, app)
% True if the pose FK(q) matches the desired pose within tolerance.
if isempty(q) || any(~isfinite(q)), ok = false; return; end
Ta = toMat(robot.fkine(q));
ep = 1000*norm(Ta(1:3,4) - Td(1:3,4));
eo = rad2deg(acos(max(-1, min(1, (trace(Td(1:3,1:3)'*Ta(1:3,1:3)) - 1)/2))));
ok = ep <= app.lim.posTol_mm && eo <= app.lim.oriTol_deg;
end

function ver = verifyTrajectory(Q, geo, app)
% Independent FK check of every ikcon pose + limits, speed and clearance.
N = size(Q,1);
ep = zeros(N,1); eo = zeros(N,1); clr = zeros(N,1); zm = zeros(N,1);
for k = 1:N
    Ta = toMat(app.robot.fkine(Q(k,:)));        % Pose the IK solution actually produces
    Td = geo.T(:,:,k);                           % Desired geometric pose
    ep(k) = 1000*norm(Ta(1:3,4) - Td(1:3,4));    % Position error (mm)
    eo(k) = rad2deg(acos(max(-1, min(1, (trace(Td(1:3,1:3)'*Ta(1:3,1:3)) - 1)/2))));
    [clr(k), zm(k)] = armClearance(Q(k,:), app);
end
spd = rad2deg(max(max(abs(diff(Q))))) / (app.Tmove/(N-1));
inLim = all(all(Q >= app.qlim(:,1)' - 1e-9 & Q <= app.qlim(:,2)' + 1e-9));
q5 = rad2deg(asin(min(abs(sin(Q(:,5))))));
ver.ok = max(ep) <= app.lim.posTol_mm && max(eo) <= app.lim.oriTol_deg && inLim && ...
         spd <= app.lim.vMax && min(clr) >= app.lim.clearMin && min(zm) >= app.lim.floorZ;
ver.msg = { ...
    sprintf('Maximum FK position error: %.4f mm', max(ep)), ...
    sprintf('Maximum FK orientation error: %.4f deg', max(eo)), ...
    sprintf('All joint limits valid: %d', inLim), ...
    sprintf('Peak joint speed: %.1f deg/s', spd), ...
    sprintf('Closest |q5|: %.2f deg', q5), ...
    sprintf('Minimum arm-sphere gap: %.1f mm', 1000*min(clr)), ...
    sprintf('RESULT: %s', ternary(ver.ok, 'PASS', 'FAIL'))};
end

%% 19. INTERPOLATE, DRAW AND RECORD THE ANIMATION
function animateRobot(robot, Q, geo, app, saveFiles, lat, lon, rho)
% Interpolate between EXISTING joint solutions, no new IK calls (Part 1).
N  = size(Q,1);
nF = round(app.Tmove*app.fps);           % 900 frames -> 60 s at 15 fps
tS = linspace(0, app.Tmove, N);
tF = linspace(0, app.Tmove, nF)';
QF = interp1(tS, Q, tF, 'pchip');        % Shape-preserving cubic interpolation

% Achieved tool positions and tool Z axes from FK of interpolated joints.
PA = zeros(nF,3); ZA = zeros(nF,3);
for k = 1:nF
    Tk = toMat(robot.fkine(QF(k,:)));
    PA(k,:) = Tk(1:3,4)'; ZA(k,:) = Tk(1:3,3)';
end

% Close an earlier animation window if the GUI has already drawn one.
old = findall(0, 'Type', 'figure', 'Name', 'UR5 Part 2 Animation');
if ~isempty(old), close(old); end
f = figure('Name', 'UR5 Part 2 Animation', 'Color', 'w', 'Position', [100 80 1100 700]);
ax = axes('Parent', f);

% The arm is drawn directly from the DH frame origins and updated with set()
% every frame. (SerialLink.animate finds its graphics by searching for a
% tag; when that search fails the arm silently freezes, so it is not used.)
ws = [-0.35 0.75 -0.6 0.5 0 0.8];                         % Tighter view: robot + sphere fill the frame
if exist('theme', 'file') || exist('theme', 'builtin')
    theme(f, 'light');                                    % R2025a+: force white background like Part 1
end
hold(ax, 'on');
O = frameOrigins(QF(1,:), app.DH);                        % Frames 0..6 at first pose
armLinks  = plot3(ax, O(:,1), O(:,2), O(:,3), '-', ...
    'Color', [0.85 0.33 0.10], 'LineWidth', 7);           % Links
armJoints = plot3(ax, O(:,1), O(:,2), O(:,3), 'o', 'MarkerSize', 9, ...
    'MarkerFaceColor', [0.25 0.25 0.25], 'MarkerEdgeColor', 'k');   % Joints
plot3(ax, 0, 0, 0, 'ks', 'MarkerSize', 16, 'MarkerFaceColor', 'k');  % Robot base
[XT,YT] = meshgrid(ws(1:2), ws(3:4));
surf(ax, XT, YT, zeros(size(XT)), 'FaceColor', [0.85 0.85 0.85], ...
     'FaceAlpha', 0.35, 'EdgeColor', 'none');             % Table at z = 0
fprintf('Joint travel over the circle (deg), q1 to q6:\n');
disp(rad2deg(max(QF) - min(QF)));                         % Should NOT be all zeros

% Transparent sphere, fixed red target circle, black x at circle centre.
[SX,SY,SZ] = sphere(44);
surf(ax, geo.c(1)+geo.r*SX, geo.c(2)+geo.r*SY, geo.c(3)+geo.r*SZ, ...
     'FaceColor', [0.45 0.72 0.92], 'FaceAlpha', 0.2, 'EdgeColor', 'none');
plot3(ax, geo.P(:,1), geo.P(:,2), geo.P(:,3), 'r-', 'LineWidth', 2.3);
plot3(ax, geo.ctr(1), geo.ctr(2), geo.ctr(3), 'kx', 'MarkerSize', 10, 'LineWidth', 2);

% An animated path trail and the tool's inward Z-axis.
trail = plot3(ax, NaN, NaN, NaN, '-', 'Color', [0.08 0.6 0.26], 'LineWidth', 2.3);
arrow = quiver3(ax, PA(1,1), PA(1,2), PA(1,3), ...
    0.085*ZA(1,1), 0.085*ZA(1,2), 0.085*ZA(1,3), 0, ...
    'Color', [0.78 0.14 0.54], 'LineWidth', 2);

% Fixed camera and axis limits keep recorded frames stable.
axis(ax, 'equal'); axis(ax, ws); axis(ax, 'manual'); view(ax, 135, 25); grid(ax, 'on');
xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)'); zlabel(ax, 'Z (m)');

% Export file names in UR5_Export next to this file (same as Part 1).
vid = [];
if saveFiles
    if ~exist(app.saveFolder, 'dir'), mkdir(app.saveFolder); end
    base = sprintf('UR5_lat%g_lon%g_r%gmm', round(lat,1), round(lon,1), round(rho*1000,1));
    videoPath   = fullfile(app.saveFolder, [base '.mp4']);
    summaryPath = fullfile(app.saveFolder, [base '_Frame_Checks.csv']);
    dataPath    = fullfile(app.saveFolder, [base '_Trajectory_Data.mat']);
    try
        vid = VideoWriter(videoPath, 'MPEG-4');   % H.264 MP4 (Windows/Mac)
    catch
        % MPEG-4 is not available on Linux / MATLAB Online -> AVI instead.
        videoPath = fullfile(app.saveFolder, [base '.avi']);
        vid = VideoWriter(videoPath, 'Motion JPEG AVI');
        fprintf('MPEG-4 not available on this system - saving AVI instead.\n');
    end
    vid.FrameRate = app.fps;
    vid.Quality = 90;
    open(vid);
    fprintf('\nRecording MP4. Keep the MATLAB figure open and unminimized.\n');
end

for k = 1:nF
    if ~isvalid(f), break; end                  % Stop if the user closed the window
    O = frameOrigins(QF(k,:), app.DH);          % Forward kinematics of this frame
    set(armLinks,  'XData', O(:,1), 'YData', O(:,2), 'ZData', O(:,3));   % Move the arm
    set(armJoints, 'XData', O(:,1), 'YData', O(:,2), 'ZData', O(:,3));
    set(trail, 'XData', PA(1:k,1), 'YData', PA(1:k,2), 'ZData', PA(1:k,3));
    set(arrow, 'XData', PA(k,1), 'YData', PA(k,2), 'ZData', PA(k,3), ...
        'UData', 0.085*ZA(k,1), 'VData', 0.085*ZA(k,2), 'WData', 0.085*ZA(k,3));
    title(ax, sprintf('UR5 | lat %.1f, lon %.1f, radius %.1f mm | t = %05.1f s', ...
        lat, lon, rho*1000, tF(k)));
    drawnow;
    if ~isempty(vid)
        writeVideo(vid, getframe(f));           % Capture the SAME figure every frame
        if mod(k-1, 150) == 0 || k == nF
            fprintf('Recorded %d / %d frames (%.1f simulated seconds)\n', k, nF, tF(k));
        end
    end
end

%% 20. EXPORT MP4, FRAME-BY-FRAME CSV AND MAT FILES
if ~isempty(vid)
    close(vid);
    trajectoryTable = table(tF, PA(:,1), PA(:,2), PA(:,3), ...
        'VariableNames', {'Time_s','ActualX_m','ActualY_m','ActualZ_m'});
    jointTable = array2table(rad2deg(QF), ...
        'VariableNames', {'q1_deg','q2_deg','q3_deg','q4_deg','q5_deg','q6_deg'});
    writetable([trajectoryTable, jointTable], summaryPath);
    Tdes = geo.T; P = geo.P; c = geo.c; r = geo.r; %#ok<NASGU>
    save(dataPath, 'Q', 'QF', 'tF', 'Tdes', 'P', 'c', 'r', 'lat', 'lon', 'rho', 'PA');
    fprintf('\nVideo saved: %s\n', videoPath);
    fprintf('Numerical CSV saved: %s\n', summaryPath);
    fprintf('MATLAB data saved: %s\n', dataPath);
    fprintf('Video duration: %.2f seconds.\n', nF/app.fps);
end
end


%% 21. SMALL HELPERS
function [lat, lon, rho] = readInputs(app)
% Read the three GUI inputs; radius converted from mm to m.
lat = app.ui.lat.Value;
lon = app.ui.lon.Value;
rho = app.ui.rho.Value/1000;
end

function setStatus(fig, lines)
% Write lines of text into the GUI status box.
app = getappdata(fig, 'app');
app.ui.status.Value = lines(:);
drawnow;
end

function updatePreview(fig, res)
% 3-D preview: base, table, sphere, requested circle (grey = not checked,
% green = accepted, red = rejected) and the arm at the first pose.
app = getappdata(fig, 'app');
[lat, lon, rho] = readInputs(app);
geo = circleGeometry(lat, lon, rho, app.c, app.r, 181);
ax = app.ui.ax3; cla(ax); hold(ax, 'on');
[SX,SY,SZ] = sphere(40);
surf(ax, app.c(1)+app.r*SX, app.c(2)+app.r*SY, app.c(3)+app.r*SZ, ...
     'FaceColor', [0.45 0.72 0.92], 'FaceAlpha', 0.25, 'EdgeColor', 'none');
col = [0.5 0.5 0.5];
if ~isempty(res), col = ternary(res.ok, [0.1 0.65 0.25], [0.85 0.15 0.15]); end
plot3(ax, geo.P(:,1), geo.P(:,2), geo.P(:,3), '-', 'Color', col, 'LineWidth', 2.5);
plot3(ax, geo.ctr(1), geo.ctr(2), geo.ctr(3), 'kx', 'MarkerSize', 10, 'LineWidth', 2);
plot3(ax, 0, 0, 0, 'ks', 'MarkerSize', 12, 'MarkerFaceColor', 'k');   % Robot base
if ~isempty(res) && isfield(res, 'Q') && ~isempty(res.Q)
    O = frameOrigins(res.Q(1,:), app.DH);                             % Arm centre-line
    plot3(ax, O(:,1), O(:,2), O(:,3), '-o', 'Color', [0.2 0.2 0.2], 'LineWidth', 3, ...
          'MarkerFaceColor', [1 0.6 0]);
end
[X,Y] = meshgrid([-0.4 0.9], [-0.6 0.6]);                             % Table at z = 0
surf(ax, X, Y, zeros(size(X)), 'FaceColor', [0.85 0.85 0.85], 'FaceAlpha', 0.3, 'EdgeColor', 'none');
axis(ax, 'equal'); xlim(ax, [-0.4 0.9]); ylim(ax, [-0.6 0.6]); zlim(ax, [0 0.8]);
view(ax, 135, 25); grid(ax, 'on');
xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)'); zlabel(ax, 'Z (m)');
title(ax, sprintf('Requested circle: lat %.2f, lon %.2f, radius %.1f mm', lat, lon, rho*1000));
end

function T = toMat(X)
% RTB 10 returns SE3 objects, RTB 9 returns 4x4 doubles - accept both.
if isa(X, 'SE3'), T = X.T; else, T = X; end
end

function out = ternary(cond, a, b)
% Inline if/else.
if cond, out = a; else, out = b; end
end