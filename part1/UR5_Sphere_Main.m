%% UR5 SPHERE TRAJECTORY | ALL-IN-ONE SCRIPT
% Original UR5 using Peter Corke's Robotics Toolbox.
% Step 5: define/verify the spherical circle and the desired tool frames.
% Step 6: solve 181 IK poses and verify all the resulting joint positions.
% Step 7: check kinematic speeds/Jacobian and export a 60-second MP4.
% One file only: generates UR5 trajectories, animation, MP4, CSV and MAT.
% Requires Peter Corke Robotics Toolbox, Optimization Toolbox, VideoWriter.
% Units: meters, radians internally; results in mm / deg / deg/s.

clear; clc; close all;

%% 1. SPHERE AND CUTTING-PLANE PARAMETERS
c = [0.45; -0.05; 0.25];       % Sphere center (robot-base frame)
r = 0.12;                      % Sphere radius
n = [0.30; 0.55; 0.78];        % Plane normal, before normalization
n = n/norm(n);                % Make plane normal a unit vector
h = 0.04;                      % Signed cutting-plane distance from sphere center
assert(abs(h) < r, 'The plane must intersect the sphere in a circle.');

o = c + h*n;                   % Center of the circle
rho = sqrt(r^2-h^2);           % Radius of the circle

%% 2. TWO PERPENDICULAR UNIT VECTORS IN THE CUTTING PLANE
reference = [0;0;1];
if abs(dot(n,reference)) > 0.95
    reference = [0;1;0];       % Avoid reference parallel to n
end

e1 = cross(n,reference);
e1 = e1/norm(e1);
e2 = cross(n,e1);

%% 3. GENERATE THE CARTESIAN PATH AND INWARD-FACING TOOL ORIENTATION
N = 181;
phi = linspace(0,2*pi,N);     % 0,2,...,360 degrees around the circle
P = zeros(N,3);               % Desired tool positions
Tdes = zeros(4,4,N);          % Desired 4x4 tool transformations

for k = 1:N
    angle = phi(k);
    p = o + rho*(e1*cos(angle)+e2*sin(angle));

    normalOut = (p-c)/r;       % Outward sphere surface normal
    zTool = -normalOut;        % Tool's local Z axis points toward sphere center
    xTool = -e1*sin(angle)+e2*cos(angle); % Circle tangent
    yTool = cross(zTool,xTool);

    R = [xTool,yTool,zTool];
    Tdes(:,:,k) = [R,p; 0 0 0 1];
    P(k,:) = p';
end

%% 4. VERIFY THE SPHERE GEOMETRY
relativeP = P-c';
sphereErr = max(abs(sqrt(sum(relativeP.^2,2))-r));
planeErr = max(abs(relativeP*n-h));
rotErr = zeros(N,1);
normalErr = zeros(N,1);

for k = 1:N
    Rd = Tdes(1:3,1:3,k);
    normalOut = (P(k,:)'-c)/r;
    rotErr(k) = norm(Rd'*Rd-eye(3),'fro');
    normalErr(k) = norm(Rd(:,3)+normalOut);
end

fprintf('\n--- STEP 5: GEOMETRY CHECK ---\n');
fprintf('Sphere surface error: %.3e m\n',sphereErr);
fprintf('Cutting plane error: %.3e m\n',planeErr);
fprintf('Maximum rotation orthogonality error: %.3e\n',max(rotErr));
fprintf('Maximum tool-normal alignment error: %.3e\n',max(normalErr));

%% 5. LOAD UR5 AND SOLVE SEQUENTIALLY SEEDED INVERSE KINEMATICS
mdl_ur5;                       % Creates the original UR5 model named ur5
ur5.qlim = repmat(deg2rad([-360 360]),6,1);

Qfull = NaN(N,6);              % Row k: joint angles for desired pose k
flagsFull = NaN(N,1);         % Numerical solver stop flag
objectives = NaN(N,1);        % Numerical pose objective, not a distance
qSeed = deg2rad([0 -90 90 -90 -90 0]);

fprintf('\nSolving IK for %d poses.\n',N);
for k = 1:N
    % Suppress repeated toolbox-internal 'exitflag_ = 5' messages.
    % evalc captures text printed by ikcon, while its output variables
    % still become available for the normal checks below.
    evalc('[qNew,objective,flag] = ur5.ikcon(Tdes(:,:,k),qSeed);');

    if isempty(qNew) || numel(qNew) ~= 6 || any(~isfinite(qNew))
        error('Invalid IK angles at path sample %d.',k);
    end
    Qfull(k,:) = qNew(:)';
    flagsFull(k) = flag;
    objectives(k) = objective;
    qSeed = Qfull(k,:);        % NEXT IK solve begins from previous result
end

%% 6. VERIFY ALL SOLVED POSES AGAINST FK AND JOINT LIMITS
positionErrorsMM = zeros(N,1);
orientationErrorsDeg = zeros(N,1);

for k = 1:N
    Td = Tdes(:,:,k);         % Desired geometric pose from Step 5
    Ta = ur5.fkine(Qfull(k,:)).T; % Pose the IK solution actually produces
    positionErrorsMM(k) = 1000*norm(Ta(1:3,4)-Td(1:3,4));

    rotationDifference = Td(1:3,1:3)'*Ta(1:3,1:3);
    angleCos = (trace(rotationDifference)-1)/2;
    angleCos = max(-1,min(1,angleCos));
    orientationErrorsDeg(k) = rad2deg(acos(angleCos));
end

limitsOK = all(all(Qfull >= ur5.qlim(:,1)'-1e-9 & ...
                   Qfull <= ur5.qlim(:,2)'+1e-9));
closureDeg = rad2deg(Qfull(end,:)-Qfull(1,:));

fprintf('\n--- STEP 6: FULL-CIRCLE IK CHECK ---\n');
fprintf('Maximum FK position error: %.4f mm\n',max(positionErrorsMM));
fprintf('Maximum FK orientation error: %.4f deg\n',max(orientationErrorsDeg));
fprintf('Unsuccessful optimizer exit flags: %d\n',sum(flagsFull<=0));
fprintf('All joint limits valid: %d\n',limitsOK);
disp('Final minus starting joint angles (deg), q1 through q6:');
disp(closureDeg);

%% 7. ANALYZE JOINT SPEEDS OVER THE REQUESTED 60-SECOND CIRCLE
Tmove = 60;
t = linspace(0,Tmove,N);
dt = t(2)-t(1);               % 60 / 180 = 1/3 second
velocitiesDeg = rad2deg(diff(Qfull,1,1))/dt;
accelerationsDeg = diff(velocitiesDeg,1,1)/dt;

fprintf('\n--- STEP 7: SAMPLED MOTION CHECK ---\n');
disp('Peak sampled joint speeds (deg/s), q1 through q6:');
disp(max(abs(velocitiesDeg),[],1));
disp('Peak sampled accelerations (deg/s^2), q1 through q6:');
disp(max(abs(accelerationsDeg),[],1));

[~,criticalIndex] = min(abs(Qfull(:,5)));
J = ur5.jacob0(Qfull(criticalIndex,:));
Jscaled = [J(1:3,:)/0.85; J(4:6,:)];
sigma = svd(Jscaled);
fprintf('Closest sampled wrist q5: %.4f deg at phi=%.1f deg\n', ...
    rad2deg(Qfull(criticalIndex,5)),rad2deg(phi(criticalIndex)));
fprintf('Minimum singular value (scaled Jacobian): %.6e\n',min(sigma));

% Report warnings, do not hide near-singularity or tool-path errors.
if ~limitsOK || any(flagsFull<=0)
    warning('Review the joint-limit or IK optimizer failures before export.');
end
if max(positionErrorsMM)>1 || max(orientationErrorsDeg)>1
    warning('One or more IK pose errors exceeded the provisional tolerance.');
end

%% 8. VISUALIZE JOINT MOTION AND EXPORT THE ANIMATED MP4
figure('Name','UR5 Joint Angles (181 samples)');
plot(rad2deg(phi),rad2deg(Qfull),'LineWidth',1.25);
grid on;
xlabel('Path angle (deg)');
ylabel('Joint angle (deg)');
title('UR5 joint configurations over the 360-degree circle');
legend('q1','q2','q3','q4','q5','q6','Location','bestoutside');

% Everything below executes in this SAME script. No helper file needed.
%% 9. EXPORT SETTINGS AND FRAME INTERPOLATION
% Reuse Tmove = 60 from Step 7 above.
fps = 15;                            % MP4 playback frames per second
scriptFolder = fileparts(mfilename('fullpath'));
saveFolder = fullfile(scriptFolder, 'UR5_Export');
if ~exist(saveFolder, 'dir')
    mkdir(saveFolder);
end
videoPath = fullfile(saveFolder, 'UR5_Sphere_60s.mp4');
summaryPath = fullfile(saveFolder, 'UR5_Sphere_Frame_Checks.csv');
dataPath = fullfile(saveFolder, 'UR5_Sphere_Trajectory_Data.mat');
snapshotPath = fullfile(saveFolder, 'UR5_Sphere_Wrist_160deg.png');

% The original IK was solved at 181 positions over 60 s.
tOriginal = linspace(0, Tmove, size(Qfull,1));

% Create 900 timestamps, including the start and end poses.
% At 15 fps, the resulting MP4 plays for 60 seconds.
numFrames = round(Tmove * fps);          % 900 frames -> 60 s at 15 fps
tFrames = linspace(0, Tmove, numFrames)';
phiFrames = interp1(tOriginal, phi(:), tFrames, 'linear');

% Interpolate between EXISTING joint solutions, no new IK calls.
% 'pchip' is shape-preserving piecewise cubic interpolation; unlike simply
% duplicating the 181 poses, this provides intermediate joint angles.
Qframes = interp1(tOriginal, Qfull, tFrames, 'pchip');
assert(numFrames == numel(tFrames));

%% 10. VERIFY INTERPOLATED POSES AGAINST THE SPHERE EQUATIONS
actualP = zeros(numFrames,3);
posErrorMM = zeros(numFrames,1);
oriErrorDeg = zeros(numFrames,1);
normalErrorDeg = zeros(numFrames,1);

for k = 1:numFrames
    angle = phiFrames(k);

    % Recompute the exact geometric target at the current path angle.
    pDesired = o + rho*(e1*cos(angle) + e2*sin(angle));
    outwardNormal = (pDesired-c)/r;
    zDesired = -outwardNormal;
    xDesired = -e1*sin(angle) + e2*cos(angle);
    yDesired = cross(zDesired, xDesired);
    Rdesired = [xDesired, yDesired, zDesired];

    % Forward kinematics: what interpolated joint angles actually produce.
    TactualFrame = ur5.fkine(Qframes(k,:)).T;
    pActual = TactualFrame(1:3,4);
    Ractual = TactualFrame(1:3,1:3);
    actualP(k,:) = pActual';

    % Error in millimeters.
    posErrorMM(k) = 1000*norm(pActual-pDesired);

    % Full orientation error in degrees; clamp for floating-point safety.
    cosError = (trace(Rdesired'*Ractual)-1)/2;
    cosError = max(-1,min(1,cosError));
    oriErrorDeg(k) = rad2deg(acos(cosError));

    % How well is the ACTUAL tool Z-axis aimed toward the sphere center?
    cosNormal = dot(-Ractual(:,3), outwardNormal);
    cosNormal = max(-1,min(1,cosNormal));
    normalErrorDeg(k) = rad2deg(acos(cosNormal));
end

% Finite-difference joint-speed and acceleration estimates at video rate.
velocityDeg = rad2deg(diff(Qframes,1,1))*fps;
accelerationDeg = diff(velocityDeg,1,1)*fps;
peakSpeedPerJoint = max(abs(velocityDeg),[],1);
peakAccelPerJoint = max(abs(accelerationDeg),[],1);

% Numerical joint-limit check at ALL interpolated video frames.
limitsOK = all(all(Qframes >= ur5.qlim(:,1)'-1e-9 & ...
                   Qframes <= ur5.qlim(:,2)'+1e-9));

[maxPosErrorMM, maxPosIndex] = max(posErrorMM);
[maxOriErrorDeg, maxOriIndex] = max(oriErrorDeg);
[~, wristIndex] = min(abs(Qframes(:,5)));

fprintf('\n========== UR5 ANIMATION QUALITY CHECK ==========' );
fprintf('\nDuration: %.1f s | video: %d fps | frames: %d\n', ...
    Tmove, fps, numFrames);
fprintf('Maximum INTERPOLATED FK position error: %.4f mm (t=%.2f s)\n', ...
    maxPosErrorMM, tFrames(maxPosIndex));
fprintf('Maximum INTERPOLATED orientation error: %.4f deg (t=%.2f s)\n', ...
    maxOriErrorDeg, tFrames(maxOriIndex));
fprintf('Maximum sphere-normal alignment error: %.4f deg\n', ...
    max(normalErrorDeg));
fprintf('Joint limits valid at all video frames: %d\n', limitsOK);
fprintf('Closest |q5|: %.4f deg (path %.1f deg)\n', ...
    abs(rad2deg(Qframes(wristIndex,5))), rad2deg(phiFrames(wristIndex)));
disp('Peak joint-speed estimates (deg/s), q1 to q6:');
disp(peakSpeedPerJoint);
disp('Peak joint-acceleration estimates (deg/s^2), q1 to q6:');
disp(peakAccelPerJoint);

if ~limitsOK
    warning('Joint limits were exceeded between the original IK samples.');
end
if maxPosErrorMM > 1 || maxOriErrorDeg > 1
    warning(['Interpolated trajectory exceeds our provisional 1-mm / 1-deg ', ...
             'quality thresholds. Review the diagnostic CSV before using it.']);
end

%% 11. EXPORT FRAME-BY-FRAME CSV AND MAT FILES
trajectoryTable = table(tFrames, rad2deg(phiFrames), ...
    actualP(:,1), actualP(:,2), actualP(:,3), ...
    posErrorMM, oriErrorDeg, normalErrorDeg, ...
    'VariableNames', {'Time_s','PathAngle_deg','ActualX_m','ActualY_m', ...
                      'ActualZ_m','PositionError_mm', ...
                      'OrientationError_deg','NormalError_deg'});
jointTable = array2table(rad2deg(Qframes), ...
    'VariableNames', {'q1_deg','q2_deg','q3_deg', ...
                      'q4_deg','q5_deg','q6_deg'});
writetable([trajectoryTable, jointTable], summaryPath);

% Save original targets AND interpolated values for reanalysis.
save(dataPath, 'Qfull', 'Qframes', 'tFrames', 'phiFrames', ...
    'Tdes', 'P', 'c', 'r', 'o', 'rho', 'e1', 'e2', ...
    'actualP', 'posErrorMM', 'oriErrorDeg', 'normalErrorDeg', ...
    'peakSpeedPerJoint', 'peakAccelPerJoint');

%% 12. DRAW ROBOT, SPHERE, CIRCLE, AND LIVE TRAIL
% Close an earlier export window if this script has already been run.
oldFigures = findall(0, 'Type', 'figure', 'Name', 'UR5 Video Export');
if ~isempty(oldFigures)
    close(oldFigures);
end

fig = figure('Name', 'UR5 Video Export', ...
    'Color', 'w', 'Units', 'pixels', 'Position', [80 80 1100 700]);
ax = axes('Parent', fig);
axes(ax);

% Unique name prevents other saved UR5 figures from moving with this one.
robotMovie = SerialLink(ur5, 'name', 'UR5_MP4_Export');

% Plot ONCE at the first pose, without automatic frame delays.
robotMovie.plot(Qframes(1,:), ...
    'workspace', [-0.7 0.9 -0.7 0.7 -0.3 0.95], ...
    'delay', 0, 'notiles', 'noshadow', 'noname', 'nowrist');
hold(ax, 'on');

% Transparent physical sphere and fixed red target circle.
[SX,SY,SZ] = sphere(44);
surf(ax, c(1)+r*SX, c(2)+r*SY, c(3)+r*SZ, ...
    'FaceColor', [0.45 0.72 0.92], 'FaceAlpha', 0.20, ...
    'EdgeColor', 'none');
plot3(ax, P(:,1), P(:,2), P(:,3), ...
    'r-', 'LineWidth', 2.3);
plot3(ax, P(1,1), P(1,2), P(1,3), ...
    'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 6);

% An animated path trail, achieved tool position, and its inward Z-axis.
trail = plot3(ax, NaN, NaN, NaN, ...
    '-', 'Color', [0.08 0.60 0.26], 'LineWidth', 2.3);
tip = plot3(ax, actualP(1,1), actualP(1,2), actualP(1,3), ...
    'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 6);
zTool = ur5.fkine(Qframes(1,:)).T;
zUnit = zTool(1:3,3);
inwardArrow = quiver3(ax, actualP(1,1), actualP(1,2), actualP(1,3), ...
    0.085*zUnit(1), 0.085*zUnit(2), 0.085*zUnit(3), 0, ...
    'Color', [0.78 0.14 0.54], 'LineWidth', 2);

% Fixed camera and axis limits keep recorded frames stable.
axis(ax, 'equal');
xlim(ax, [-0.7 0.9]);
ylim(ax, [-0.7 0.7]);
zlim(ax, [-0.3 0.95]);
axis(ax, 'manual');
view(ax, 135, 25);
grid(ax, 'on');
xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)'); zlabel(ax, 'Z (m)');
set(ax, 'FontSize', 10);
title(ax, 'UR5 | Red: target, Green: achieved trail, Pink: tool Z');
drawnow;

%% 13. RECORD 60-SECOND MP4 (RESIZE-SAFE)
% IMPORTANT: VideoWriter requires ALL frames to have identical dimensions.
% Maximizing/resizing the MATLAB figure changes getframe(fig).cdata size.
% Normalize EVERY captured image into a fixed 1280 x 720 video canvas.
% Preserve image proportions with white letterboxing rather than distortion.
videoWidth = 1280;                % Fixed output width, pixels (even for H.264)
videoHeight = 720;                % Fixed output height, pixels (even for H.264)
hasImageResize = exist('imresize','file') == 2; % Optional Image Processing Toolbox

video = VideoWriter(videoPath, 'MPEG-4');
video.FrameRate = fps;
video.Quality = 90;
open(video);

fprintf('\nRecording fixed-resolution %dx%d MP4. You may maximize/resize the figure.\n', ...
    videoWidth, videoHeight);
fprintf('Keep the figure open and unminimized while recording.\n');
try
    for k = 1:numFrames
        % Update the 6-DOF stick model to the next interpolated configuration.
        robotMovie.animate(Qframes(k,:));

        % Update overlays without recreating graphics objects.
        set(trail, 'XData', actualP(1:k,1), ...
                   'YData', actualP(1:k,2), ...
                   'ZData', actualP(1:k,3));
        set(tip, 'XData', actualP(k,1), ...
                 'YData', actualP(k,2), ...
                 'ZData', actualP(k,3));

        currentPose = ur5.fkine(Qframes(k,:)).T;
        currentZ = currentPose(1:3,3);
        set(inwardArrow, 'XData', actualP(k,1), ...
                         'YData', actualP(k,2), ...
                         'ZData', actualP(k,3), ...
                         'UData', 0.085*currentZ(1), ...
                         'VData', 0.085*currentZ(2), ...
                         'WData', 0.085*currentZ(3));

        title(ax, sprintf('UR5 Sphere | t = %05.1f / %.0f s | path = %05.1f deg', ...
            tFrames(k), Tmove, rad2deg(phiFrames(k))));
        drawnow;

        % Capture the current figure. Its native size MAY change if resized.
        movieFrame = getframe(fig);
        capturedRGB = movieFrame.cdata;
        [captureH, captureW, ~] = size(capturedRGB);

        % Fit the captured image inside a constant 1280x720 canvas.
        % Keep aspect ratio (add white bars if proportions do not match).
        scale = min(videoWidth/captureW, videoHeight/captureH);
        fitW = max(1, min(videoWidth, round(captureW*scale)));
        fitH = max(1, min(videoHeight, round(captureH*scale)));

        if hasImageResize
            fittedRGB = imresize(capturedRGB, [fitH fitW], 'bilinear');
        else
            % Base-MATLAB fallback: nearest-neighbor resizing, no toolbox.
            xPixels = round(linspace(1, captureW, fitW));
            yPixels = round(linspace(1, captureH, fitH));
            fittedRGB = capturedRGB(yPixels, xPixels, :);
        end

        fixedRGB = repmat(uint8(255), videoHeight, videoWidth, 3);
        left = floor((videoWidth-fitW)/2)+1;
        top = floor((videoHeight-fitH)/2)+1;
        fixedRGB(top:top+fitH-1, left:left+fitW-1, :) = fittedRGB;

        % Always send precisely the SAME pixel dimensions to VideoWriter.
        writeVideo(video, fixedRGB);

        % Snapshot is exactly the same normalized view as the video.
        if k == wristIndex
            imwrite(fixedRGB, snapshotPath);
        end

        if mod(k-1, 150) == 0 || k == numFrames
            fprintf('Recorded %d / %d frames (%.1f simulated seconds)\n', ...
                k, numFrames, tFrames(k));
        end
    end
catch ME
    close(video);
    rethrow(ME);
end
close(video);

fprintf('\nMP4 saved: %s\n', videoPath);
fprintf('Numerical CSV saved: %s\n', summaryPath);
fprintf('MATLAB data saved: %s\n', dataPath);
fprintf('Critical-wrist snapshot saved: %s\n', snapshotPath);
fprintf('MP4 video duration: %.2f seconds.\n', ...
    numFrames/fps);
