clear; clc;
% =========================================================================
% Attitude plan: Nadir pointing by default, ground station tracking during
% passes, smooth slews between the two modes.
%
% Body frame convention used here:
%   -Z body : camera boresight (points at target)
%   +X body : as close as possible to velocity (ram)
%   +Y body : completes right-handed frame (~ orbit normal in nadir mode)
%
% Output: q_plan (Nx4, scalar-first, ECI -> Body) = reference attitude
%         for the attitude controller / HIL.
% =========================================================================

%% 1. Orbit (same as Mission_1)
a    = 6927.98 * 1e3;
ecc  = 1e-06;
incl = 97.40;
raan = 78.50;
argp = 0;
nu   = 180;

% Orbit elements above are defined at this epoch (do NOT move it to change
% the analysis time - that moves the orbit itself)
epoch = datetime(2026, 11, 4, 7, 0, 0);

% Analysis window: 14 Nov pass (AOS 19:30:00, TCA 19:33:50, LOS 19:37:40 UTC)
startTime  = datetime(2026, 11, 14, 19, 28, 0);
stopTime   = datetime(2026, 11, 14, 19, 40, 0);
sampleTime = 1;             % [s] smaller step = better rate/torque estimate

% --- Stage 1: propagate from epoch to start of analysis window ---
sc0 = satelliteScenario(epoch, startTime, 60);
numericalPropagator(sc0, 'ODESolver', 'ode45', 'GravitationalPotentialModel', 'oblate-ellipsoid');
sat0 = satellite(sc0, a, ecc, incl, raan, argp, nu, 'OrbitPropagator', 'numerical');
[r_start, v_start] = states(sat0, startTime, 'CoordinateFrame', 'inertial');

% Osculating elements at window start
[a1, ecc1, incl1, raan1, argp1, nu1, ~, arglat1] = ijk2keplerian(r_start, v_start);
if isnan(argp1) || isnan(nu1)          % near-circular: use argument of latitude
    argp1 = 0;
    nu1   = arglat1;
end
fprintf('Propagated epoch %s -> window start %s\n', string(epoch), string(startTime));

% --- Stage 2: analysis scenario over the window only ---
sc = satelliteScenario(startTime, stopTime, sampleTime);
numericalPropagator(sc, 'ODESolver', 'ode45', 'GravitationalPotentialModel', 'oblate-ellipsoid');
sat = satellite(sc, a1, ecc1, incl1, raan1, argp1, nu1, 'Name', 'TSC-P', 'OrbitPropagator', 'numerical');

%% 2. Ground station: 18°51'52" N, 99°13'01" E
gs_lat = 18 + 51/60 + 52/3600;     % [deg]
gs_lon = 99 + 13/60 +  1/3600;     % [deg]
gs_alt = 390;                        % [m] set real station altitude
minElevation = 53;                 % [deg] min elevation to track; 10 = full pass)

gs = groundStation(sc, gs_lat, gs_lon, 'Altitude', gs_alt, ...
                   'MinElevationAngle', minElevation, 'Name', 'GS');

%% 3. Attitude planning parameters
slewTime = 60;                     % [s] time to slew nadir <-> target (longer = more overshoot past AOS tilt)
cam_dir_Body = [0; 0; -1];         % camera boresight in body frame

% Spacecraft inertia [kg m^2]  TODO: replace with your satellite's values
J = diag([0.10, 0.10, 0.05]);

%% 4. Satellite states (ECI) and station position (ECI)
[r_eci, v_eci, t] = states(sat, 'CoordinateFrame', 'inertial');
N  = numel(t);
ts = seconds(t - t(1));            % elapsed time [s]

gs_ecef = lla2ecef([gs_lat, gs_lon, gs_alt])';
gs_eci  = zeros(3, N);
for k = 1:N
    gs_eci(:, k) = ecef2eci(datevec(t(k)), gs_ecef);
end

%% 5. Pass windows (access) -> blend weight w(t): 0 = nadir, 1 = target
ac = access(sat, gs);
passes = accessIntervals(ac);
disp(passes(:, {'StartTime', 'EndTime', 'Duration'}));

w = zeros(1, N);
for p = 1:height(passes)
    t_aos = seconds(passes.StartTime(p) - t(1));
    t_los = seconds(passes.EndTime(p)   - t(1));
    for k = 1:N
        tk = ts(k);
        if tk >= t_aos && tk <= t_los
            wk = 1;                                                  % tracking
        elseif tk >= t_aos - slewTime && tk < t_aos
            wk = 0.5 * (1 - cos(pi * (tk - (t_aos - slewTime)) / slewTime)); % slew in
        elseif tk > t_los && tk <= t_los + slewTime
            wk = 0.5 * (1 + cos(pi * (tk - t_los) / slewTime));      % slew out
        else
            wk = 0;
        end
        w(k) = max(w(k), wk);
    end
end

%% 6. Build nadir and target attitudes, then rate-matched slews
q_nadir  = zeros(N, 4);
q_target = zeros(N, 4);
for k = 1:N
    r = r_eci(:, k);
    v = v_eci(:, k);

    % Nadir: camera (-Z) to Earth center  ->  +Z body = zenith
    q_nadir(k, :)  = dcm2quat(pointingDCM(-r, v));

    % Target: camera (-Z) to ground station
    q_target(k, :) = dcm2quat(pointingDCM(gs_eci(:, k) - r, v));
end
% Rate-matched slews (cubic Hermite on the rotation vector, nadir frame).
% Offset phi = rotation from nadir attitude to body attitude.
%   Slew in : phi goes 0 -> phi(AOS), rate 0 -> tracking rate at AOS
%   Slew out: phi goes phi(LOS) -> 0, rate tracking rate at LOS -> 0
% No rate step at AOS/LOS -> no torque spike for the controller.
C_nadir_all  = quat2dcm(q_nadir);
C_target_all = quat2dcm(q_target);
R_off = @(k) C_target_all(:, :, k) * C_nadir_all(:, :, k)';   % nadir -> body (tracking)

q_plan = q_nadir;                                  % default: nadir
for p = 1:height(passes)
    t_aos = seconds(passes.StartTime(p) - t(1));
    t_los = seconds(passes.EndTime(p)   - t(1));
    iA = find(ts >= t_aos, 1, 'first');            % first tracking sample
    iL = find(ts <= t_los, 1, 'last');             % last tracking sample

    % Tracking
    q_plan(iA:iL, :) = q_target(iA:iL, :);

    % Offset and its rate at AOS / LOS (finite difference)
    phA  = rotvec(R_off(iA));
    dphA = (rotvec(R_off(iA+1)) - phA) / (ts(iA+1) - ts(iA));
    phL  = rotvec(R_off(iL));
    dphL = (phL - rotvec(R_off(iL-1))) / (ts(iL) - ts(iL-1));

    % Slew in
    idxIn = find(ts >= t_aos - slewTime & ts < t_aos);
    for k = idxIn(:)'
        s  = (ts(k) - (t_aos - slewTime)) / slewTime;          % 0 -> 1
        ph = (3*s^2 - 2*s^3) * phA + (s^3 - s^2) * slewTime * dphA;
        q_plan(k, :) = dcm2quat(rotvecExp(ph) * C_nadir_all(:, :, k));
    end

    % Slew out
    idxOut = find(ts > t_los & ts <= t_los + slewTime);
    for k = idxOut(:)'
        s  = (ts(k) - t_los) / slewTime;                        % 0 -> 1
        ph = (2*s^3 - 3*s^2 + 1) * phL + (s^3 - 2*s^2 + s) * slewTime * dphL;
        q_plan(k, :) = dcm2quat(rotvecExp(ph) * C_nadir_all(:, :, k));
    end
end
q_nadir = fixQuatSign(q_nadir);
q_plan  = fixQuatSign(q_plan);

%% 7. Check: pointing error to station during pass, body rates, torque
C_plan = quat2dcm(q_plan);                 % 3x3xN, ECI -> Body

pointErr = nan(1, N);
for k = 1:N
    cam_eci = C_plan(:, :, k)' * cam_dir_Body;
    los = gs_eci(:, k) - r_eci(:, k);
    if w(k) == 1
        pointErr(k) = acosd(max(-1, min(1, dot(cam_eci, los) / norm(los))));
    end
end

% Body angular rate from finite difference of DCM: C(k+1)*C(k)' = I - [w x]dt
omega = zeros(3, N);
for k = 1:N-1
    dt = ts(k+1) - ts(k);
    dC = C_plan(:, :, k+1) * C_plan(:, :, k)';
    S  = (dC - dC') / 2;
    omega(:, k) = -[S(3,2); S(1,3); S(2,1)] / dt;     % [rad/s] in body frame
end
omega(:, N) = omega(:, N-1);

% Required torque: T = J*alpha + omega x (J*omega)
alpha  = [diff(omega, 1, 2) ./ diff(ts(:)'), zeros(3, 1)];
torque = J * alpha + cross(omega, J * omega);

fprintf('Max pointing error during pass : %.4f deg\n', max(pointErr, [], 'omitnan'));
fprintf('Max body rate                  : %.3f deg/s\n', rad2deg(max(vecnorm(omega))));
fprintf('Max body acceleration          : %.4f deg/s^2\n', rad2deg(max(vecnorm(alpha))));
fprintf('Max required torque            : %.3e N m\n', max(vecnorm(torque)));

%% 8. Load plan into scenario + camera sensor for visual check
attTT = timetable(t(:), q_plan, 'VariableNames', {'Attitude'});
pointAt(sat, attTT, 'CoordinateFrame', 'inertial', 'Format', 'quaternion', ...
        'ExtrapolationMethod', 'nadir');

% Camera along -Z body (default sensor boresight is +Z body -> pitch 180 deg)
cam = conicalSensor(sat, 'MaxViewAngle', 10, 'MountingAngles', [0; 180; 0], 'Name', 'Camera');
acCam = access(cam, gs);
disp('Camera sees ground station (should match pass windows):');
disp(accessIntervals(acCam));

v_viewer = satelliteScenarioViewer(sc);
fieldOfView(cam);

%% 9. Plots
tsec = ts;                                 % elapsed time [s] from startTime
fig = figure('Name', 'Attitude Plan');
if exist('theme', 'file'); theme(fig, 'light'); else; set(fig, 'Color', 'w'); end

subplot(4,1,1);
plot(tsec, w, 'LineWidth', 1.5); grid on; ylim([-0.1 1.1]);
ylabel('Mode'); yticks([0 1]); yticklabels({'Nadir', 'Target'});
title('Attitude Mode (0 = Nadir, 1 = Ground Station Tracking)');

subplot(4,1,2);
plot(tsec, q_plan, 'LineWidth', 1); grid on;
ylabel('q'); legend('q_0', 'q_1', 'q_2', 'q_3', 'Location', 'eastoutside');
title('Planned Quaternion (ECI \rightarrow Body)');

subplot(4,1,3);
plot(tsec, rad2deg(omega), 'LineWidth', 1); grid on;
ylabel('\omega [deg/s]'); legend('\omega_x', '\omega_y', '\omega_z', 'Location', 'eastoutside');
title('Required Body Rate');

subplot(4,1,4);
plot(tsec, torque * 1e3, 'LineWidth', 1); grid on;
ylabel('T [mN m]'); xlabel(sprintf('Time [s] since %s UTC', string(startTime)));
legend('T_x', 'T_y', 'T_z', 'Location', 'eastoutside');
title('Required Control Torque');

%% 10. Euler angles relative to nadir reference frame
%  Reference frame = nadir attitude (x ram, y ~orbit normal, z zenith).
%  All angles = 0 in nadir mode; during a pass they show the offset
%  needed to point the camera at the ground station.
C_nadir = quat2dcm(q_nadir);                     % 3x3xN, ECI -> Nadir frame
eul = zeros(N, 3);                               % [roll pitch yaw] [deg]
for k = 1:N
    R_nadir2body = C_plan(:, :, k) * C_nadir(:, :, k)';
    [yaw_k, pitch_k, roll_k] = dcm2angle(R_nadir2body, 'ZYX');
    eul(k, :) = rad2deg([roll_k, pitch_k, yaw_k]);
end

fig2 = figure('Name', 'Euler Angles');
if exist('theme', 'file'); theme(fig2, 'light'); else; set(fig2, 'Color', 'w'); end
eulNames = {'Roll (about X)', 'Pitch (about Y)', 'Yaw (about Z)'};
for i = 1:3
    subplot(3, 1, i);
    plot(tsec, eul(:, i), 'LineWidth', 1.5); grid on;
    ylabel([eulNames{i}, ' [deg]']);
    % Shade tracking windows (AOS -> LOS)
    for p = 1:height(passes)
        xregion(seconds(passes.StartTime(p) - t(1)), seconds(passes.EndTime(p) - t(1)), ...
                'FaceColor', [1 0.6 0.6], 'FaceAlpha', 0.3);
    end
end
xlabel(sprintf('Time [s] since %s UTC', string(startTime)));
sgtitle('Euler Angles (ZYX) relative to Nadir Frame  -  shaded = tracking GS');

%% 11. Map: ground track, passes, ground station, visibility circle
r_ecef = states(sat, 'CoordinateFrame', 'ecef');
lla = ecef2lla(r_ecef');

% Split track into modes: nadir / slewing / tracking
lat_all = lla(:, 1);  lon_all = lla(:, 2);
lat_trk = lat_all;  lon_trk = lon_all;  lat_trk(w ~= 1) = NaN;  lon_trk(w ~= 1) = NaN;
isSlew  = (w > 0) & (w < 1);
lat_slw = lat_all;  lon_slw = lon_all;  lat_slw(~isSlew) = NaN;  lon_slw(~isSlew) = NaN;

% GS visibility circle at minElevation (Earth central angle)
Re = 6378.137e3;
h_sat = mean(vecnorm(r_eci)) - Re;
lambda = acosd(Re / (Re + h_sat) * cosd(minElevation)) - minElevation;   % [deg]
[lat_c, lon_c] = scircle1(gs_lat, gs_lon, lambda);

fig3 = figure('Name', 'Ground Track & Passes');
[la, lo] = breakWrap(lat_all, lon_all);
geoplot(la, lo, '-', 'Color', [0.3 0.5 1], 'LineWidth', 1.2); hold on;
[la, lo] = breakWrap(lat_slw, lon_slw);
geoplot(la, lo, '-', 'Color', [1 0.6 0], 'LineWidth', 3);
[la, lo] = breakWrap(lat_trk, lon_trk);
geoplot(la, lo, 'r-', 'LineWidth', 3);
[la, lo] = breakWrap(lat_c, lon_c);
geoplot(la, lo, 'k--', 'LineWidth', 1);
geoplot(gs_lat, gs_lon, 'k^', 'MarkerSize', 10, 'MarkerFaceColor', 'y');
geoplot(lla(1,1), lla(1,2), 'go', 'MarkerSize', 8, 'LineWidth', 2);
geobasemap('topographic');
legend('Nadir', 'Slewing', 'Tracking GS', ...
       sprintf('GS visibility (el > %d deg)', minElevation), 'Ground station', 'Start', ...
       'Location', 'southwest');
title(sprintf('Ground Track: %s to %s', string(startTime), string(stopTime)));

%% 12. Export for HIL: setpoint time series + mission properties (CSV)
%  attitude_setpoint.csv  : one row per sample (Euler setpoint, quaternion,
%                           rate/torque feedforward, orbit position, elements,
%                           ground station geometry, mode)
%  mission_properties.csv : key, value, unit, description (orbit, station,
%                           window, passes, frames, conventions)
scriptDir = fileparts(mfilename('fullpath'));
if isempty(scriptDir); scriptDir = pwd; end
outDir = fullfile(scriptDir, 'HIL_export');
if ~exist(outDir, 'dir'); mkdir(outDir); end

% Mode code per sample: 0 = nadir, 1 = slew in, 2 = tracking, 3 = slew out
modeCode = zeros(N, 1);
for p = 1:height(passes)
    t_aos = seconds(passes.StartTime(p) - t(1));
    t_los = seconds(passes.EndTime(p)   - t(1));
    modeCode(ts >= t_aos - slewTime & ts < t_aos)  = 1;
    modeCode(ts >= t_aos & ts <= t_los)            = 2;
    modeCode(ts > t_los & ts <= t_los + slewTime)  = 3;
end

% Camera tilt from nadir [deg]
camTilt = zeros(N, 1);
for k = 1:N
    cam_eci = C_plan(:, :, k)' * cam_dir_Body;
    camTilt(k) = acosd(max(-1, min(1, dot(cam_eci, -r_eci(:, k) / norm(r_eci(:, k))))));
end

% Ground station look angles to satellite
[gs_az, gs_el, gs_rng] = aer(gs, sat);

% Osculating orbital elements per sample (arglat used: orbit is near-circular)
oe = zeros(N, 5);                                   % [a ecc incl raan arglat]
for k = 1:N
    [ak, ek, ik, Ok, wk, nuk, ~, uk] = ijk2keplerian(r_eci(:, k), v_eci(:, k));
    if isnan(uk)                                    % not flagged circular: u = argp + nu
        uk = mod(wk + nuk, 360);
    end
    oe(k, :) = [ak, ek, ik, Ok, uk];
end

% UTC time strings
t_utc = t(:);
t_utc.Format = 'yyyy-MM-dd''T''HH:mm:ss''Z''';

SP = table(ts(:), string(t_utc), modeCode, ...
    eul(:, 1), eul(:, 2), eul(:, 3), ...
    q_plan(:, 1), q_plan(:, 2), q_plan(:, 3), q_plan(:, 4), ...
    rad2deg(omega(1, :))', rad2deg(omega(2, :))', rad2deg(omega(3, :))', ...
    torque(1, :)', torque(2, :)', torque(3, :)', ...
    r_eci(1, :)'/1e3, r_eci(2, :)'/1e3, r_eci(3, :)'/1e3, ...
    v_eci(1, :)'/1e3, v_eci(2, :)'/1e3, v_eci(3, :)'/1e3, ...
    lla(:, 1), lla(:, 2), lla(:, 3)/1e3, ...
    oe(:, 1)/1e3, oe(:, 2), oe(:, 3), oe(:, 4), oe(:, 5), ...
    gs_el(:), gs_az(:), gs_rng(:)/1e3, camTilt, ...
    'VariableNames', {'time_s', 'utc', 'mode', ...
    'roll_deg', 'pitch_deg', 'yaw_deg', ...
    'q0', 'q1', 'q2', 'q3', ...
    'wx_dps', 'wy_dps', 'wz_dps', ...
    'Tx_Nm', 'Ty_Nm', 'Tz_Nm', ...
    'x_eci_km', 'y_eci_km', 'z_eci_km', ...
    'vx_eci_kms', 'vy_eci_kms', 'vz_eci_kms', ...
    'lat_deg', 'lon_deg', 'alt_km', ...
    'a_km', 'ecc', 'incl_deg', 'raan_deg', 'arglat_deg', ...
    'gs_el_deg', 'gs_az_deg', 'gs_range_km', 'cam_tilt_deg'});
writetable(SP, fullfile(outDir, 'attitude_setpoint.csv'));

% ---- Mission properties ----
f   = @(x) sprintf('%.10g', x);
fT  = @(d) char(string(d, 'yyyy-MM-dd HH:mm:ss'));
props = {
    'satellite_name',        'TSC-P',              '',        'Satellite name';
    'epoch_utc',             fT(epoch),            'UTC',     'Epoch of the orbit elements below';
    'a_epoch',               f(a/1e3),             'km',      'Semi-major axis at epoch';
    'ecc_epoch',             f(ecc),               '-',       'Eccentricity at epoch';
    'incl_epoch',            f(incl),              'deg',     'Inclination at epoch';
    'raan_epoch',            f(raan),              'deg',     'RAAN at epoch';
    'argp_epoch',            f(argp),              'deg',     'Argument of perigee at epoch';
    'nu_epoch',              f(nu),                'deg',     'True anomaly at epoch';
    'propagator',            'numerical ode45, J2 (oblate-ellipsoid)', '', 'Orbit propagator and force model';
    'window_start_utc',      fT(startTime),        'UTC',     'Analysis window start (time_s = 0)';
    'window_stop_utc',       fT(stopTime),         'UTC',     'Analysis window end';
    'sample_time',           f(sampleTime),        's',       'Time step of attitude_setpoint.csv';
    'num_samples',           f(N),                 '-',       'Rows in attitude_setpoint.csv';
    'a_window_start',        f(a1/1e3),            'km',      'Osculating semi-major axis at window start';
    'ecc_window_start',      f(ecc1),              '-',       'Osculating eccentricity at window start';
    'incl_window_start',     f(incl1),             'deg',     'Osculating inclination at window start';
    'raan_window_start',     f(raan1),             'deg',     'Osculating RAAN at window start';
    'argp_window_start',     f(argp1),             'deg',     'Osculating argument of perigee at window start';
    'nu_window_start',       f(nu1),               'deg',     'Osculating true anomaly at window start';
    'gs_name',               'GS',                 '',        'Ground station name';
    'gs_lat',                f(gs_lat),            'deg',     'Ground station latitude (18 51 52 N)';
    'gs_lon',                f(gs_lon),            'deg',     'Ground station longitude (99 13 01 E)';
    'gs_alt',                f(gs_alt),            'm',       'Ground station altitude';
    'min_elevation',         f(minElevation),      'deg',     'Minimum elevation for tracking';
    'slew_time',             f(slewTime),          's',       'Slew duration nadir <-> tracking (rate-matched)';
    'camera_axis_body',      '-Z',                 '',        'Camera boresight in body frame';
    'ram_axis_body',         '+X',                 '',        'Body axis kept closest to velocity';
    'Jxx',                   f(J(1,1)),            'kg m^2',  'Inertia (PLACEHOLDER - replace)';
    'Jyy',                   f(J(2,2)),            'kg m^2',  'Inertia (PLACEHOLDER - replace)';
    'Jzz',                   f(J(3,3)),            'kg m^2',  'Inertia (PLACEHOLDER - replace)';
    'euler_reference_frame', 'nadir frame',        '',        'x = ram, y = orbit normal, z = zenith; all angles 0 in nadir mode';
    'euler_sequence',        'ZYX',                '',        'yaw -> pitch -> roll, nadir frame -> body';
    'quaternion_convention', 'scalar-first',       '',        'q = [q0 q1 q2 q3], rotation ECI (GCRF) -> body';
    'rate_frame',            'body',               'deg/s',   'wx, wy, wz: body angular rate setpoint (inertial, in body axes)';
    'torque_meaning',        'spacecraft torque',  'N m',     'Required torque on spacecraft in body axes; reaction wheel torque = -T';
    'mode_codes',            '0 nadir; 1 slew in; 2 tracking; 3 slew out', '', 'Values of column mode';
    'num_passes',            f(height(passes)),    '-',       'Passes in the window';
    };
for p = 1:height(passes)
    pre = sprintf('pass%d_', p);
    props(end+1, :) = {[pre 'aos_utc'], fT(passes.StartTime(p)), 'UTC', 'Acquisition of signal'};
    props(end+1, :) = {[pre 'los_utc'], fT(passes.EndTime(p)),   'UTC', 'Loss of signal'};
    props(end+1, :) = {[pre 'aos_time'], f(seconds(passes.StartTime(p) - t(1))), 's', 'AOS in time_s'};
    props(end+1, :) = {[pre 'los_time'], f(seconds(passes.EndTime(p) - t(1))),   's', 'LOS in time_s'};
end
props = [props; {
    'max_cam_tilt',          f(max(camTilt)),                      'deg',    'Max camera angle from nadir';
    'max_rate',              f(rad2deg(max(vecnorm(omega)))),      'deg/s',  'Max body rate';
    'max_accel',             f(rad2deg(max(vecnorm(alpha)))),      'deg/s^2','Max body angular acceleration';
    'max_torque',            f(max(vecnorm(torque))),              'N m',    'Max required torque (placeholder J)';
    }];
MP = cell2table(props, 'VariableNames', {'key', 'value', 'unit', 'description'});
writetable(MP, fullfile(outDir, 'mission_properties.csv'));

fprintf('HIL export written to %s\n', outDir);
fprintf('  attitude_setpoint.csv  (%d rows x %d columns)\n', height(SP), width(SP));
fprintf('  mission_properties.csv (%d rows)\n', height(MP));

%% ===== Local functions =====
function [lat, lon] = breakWrap(lat, lon)
    % Insert NaN where longitude wraps at +/-180 deg so lines don't cross the map
    lat = lat(:);  lon = lon(:);
    idx = find(abs(diff(lon)) > 180);
    for k = numel(idx):-1:1
        j = idx(k);
        lat = [lat(1:j); NaN; lat(j+1:end)];
        lon = [lon(1:j); NaN; lon(j+1:end)];
    end
end

function C = pointingDCM(target_dir, v)
    % DCM ECI -> Body so that camera (-Z body) points along target_dir,
    % and +X body is as close as possible to velocity v.
    z_b = -target_dir / norm(target_dir);
    y_b = cross(z_b, v);  y_b = y_b / norm(y_b);
    x_b = cross(y_b, z_b);
    C = [x_b'; y_b'; z_b'];
end

function phi = rotvec(R)
    % Rotation matrix -> rotation vector (axis * angle) [rad]
    ax  = rotm2axang(R);
    phi = ax(1:3)' * ax(4);
end

function R = rotvecExp(phi)
    % Rotation vector [rad] -> rotation matrix
    th = norm(phi);
    if th < 1e-12
        R = eye(3);
    else
        R = axang2rotm([phi' / th, th]);
    end
end

function q = fixQuatSign(q)
    % Remove sign flips so quaternion series is continuous
    for k = 2:size(q, 1)
        if dot(q(k, :), q(k-1, :)) < 0
            q(k, :) = -q(k, :);
        end
    end
end
