clear; clc;
%% === TLE ===
TLE_lines = ["THEOS-2";
"1 58016U 23155A   26307.97273824  .00000416  00000-0  59540-4 0  9994";
"2 58016  97.9066  16.9530 0001280  99.7167 260.4190 14.81633102166120"];

fid = fopen("theos2.tle", "w");
if fid < 0
    error("Could not open theos2.tle for writing.");
end
fprintf(fid, "%s\n", TLE_lines(2:3));
fclose(fid);

%% === Satellite scenario ===
start_time  = datetime(2026, 11, 4, 15, 30, 0, 'TimeZone', 'UTC');
stop_time   = start_time + hours(0.3);
sample_time = 1;                    % [s]
sc  = satelliteScenario(start_time, stop_time, sample_time);
sat = satellite(sc, "theos2.tle", 'Name', 'THEOS-2');
pointAt(sat, "nadir");

%% === Ground station ===
gs_lat  = 13.101491536209627;       % [deg]
gs_long = 100.9302021144367;        % [deg]
gs_alt  = 54;                       % [m]
minElevation = 50;                  % [deg]
gs = groundStation(sc, gs_lat, gs_long, ...
    'Altitude', gs_alt, ...
    'MinElevationAngle', minElevation, ...
    'Name', 'TT&C');

ac = access(sat, gs);
pass_table = accessIntervals(ac);
disp(pass_table);

viewer = satelliteScenarioViewer(sc);

%% === States ===
[pos_eci_sat, vel_eci_sat, t] = states(sat, "CoordinateFrame", "inertial");
[pos_ecef_sat, vel_ecef_sat, ~] = states(sat, "CoordinateFrame", "ecef");
pos_ecef_gs = lla2ecef([gs_lat, gs_long, gs_alt]).';
[~, el_gs, rng_gs] = aer(gs, sat);

N  = size(pos_eci_sat, 2);
ts = seconds(t - t(1));             % [s] elapsed time

% Nadir body frame: z -> nadir, y -> -orbit normal, x -> ~along-track
C_eci2body = zeros(3, 3, N);
for k = 1:N
    C_eci2body(:, :, k) = nadirDCM(pos_eci_sat(:, k), vel_eci_sat(:, k));
end
q_eci_body_sat = dcm2quat(C_eci2body).';   % 4xN, scalar-first

%% === Pass window (first contiguous segment above min elevation) ===
idx = find(el_gs >= minElevation);
if isempty(idx)
    error("No pass above %g deg in this scenario window.", minElevation);
end
gap = find(diff(idx) > 1, 1);
if ~isempty(gap)
    idx = idx(1:gap);
end
k_aos = idx(1);
k_los = idx(end);

%% === Tracking angles relative to nadir (AOS -> LOS) ===
% ECEF velocity excludes Earth rotation; add it back so the frame matches ECI build
omega_E = [0; 0; 7.2921158553e-5];  % [rad/s]
vel_inert_in_ecef = vel_ecef_sat + cross(repmat(omega_E, 1, N), pos_ecef_sat);

% Euler sequence: pitch about body y (+ toward +x), then roll about body x (+ toward -y)
roll  = zeros(1, N);
pitch = zeros(1, N);
for k = idx
    r   = pos_ecef_sat(:, k);
    los = pos_ecef_gs - r;
    los_b = nadirDCM(r, vel_inert_in_ecef(:, k)) * (los / norm(los));
    pitch(k) = atan2d(los_b(1), los_b(3));
    roll(k)  = asind(-los_b(2));
end

%% === Slews: nadir -> target before AOS, target -> nadir after LOS ===
% Cubic Hermite: matches angle and rate at AOS/LOS, zero angle and rate at nadir
slewTime = 60;                      % [s]
dt = sample_time;
d_roll  = gradient(roll(idx),  dt);
d_pitch = gradient(pitch(idx), dt);

k_in  = max(1, k_aos - round(slewTime/dt)) : k_aos - 1;
k_out = k_los + 1 : min(N, k_los + round(slewTime/dt));
if numel(k_in) < round(slewTime/dt) || numel(k_out) < round(slewTime/dt)
    warning("Scenario window too short for full %g s slews; extend start/stop time.", slewTime);
end

s = (ts(k_in) - (ts(k_aos) - slewTime)) / slewTime;
h_in  = @(p, dp) (3*s.^2 - 2*s.^3) * p + (s.^3 - s.^2) * slewTime * dp;
roll(k_in)  = h_in(roll(k_aos),  d_roll(1));
pitch(k_in) = h_in(pitch(k_aos), d_pitch(1));

s = (ts(k_out) - ts(k_los)) / slewTime;
h_out = @(p, dp) (2*s.^3 - 3*s.^2 + 1) * p + (s.^3 - 2*s.^2 + s) * slewTime * dp;
roll(k_out)  = h_out(roll(k_los),  d_roll(end));
pitch(k_out) = h_out(pitch(k_los), d_pitch(end));

off_nadir = acosd(cosd(roll) .* cosd(pitch));

%% === Summary table ===
pointing = table(t.', el_gs.', rng_gs.'/1e3, off_nadir.', roll.', pitch.', ...
    'VariableNames', {'Time_UTC','Elevation_deg','Range_km', ...
                      'OffNadir_deg','Roll_deg','Pitch_deg'});

fprintf("AOS: %s   LOS: %s   (%.1f min)\n", string(t(k_aos)), string(t(k_los)), ...
        minutes(t(k_los) - t(k_aos)));
disp(pointing(k_aos:30:k_los, :));

%% === Commanded attitude (ECI -> body) ===
% Body = Rx(roll) * Ry(pitch) applied to nadir frame, yaw = 0
mode = zeros(1, N);                 % 0 = nadir, 1 = slew, 2 = tracking
mode([k_in, k_out]) = 1;
mode(idx) = 2;

q_cmd = zeros(4, N);
for k = 1:N
    cr = cosd(roll(k));  sr = sind(roll(k));
    cp = cosd(pitch(k)); sp = sind(pitch(k));
    Rx = [1 0 0; 0 cr sr; 0 -sr cr];
    Ry = [cp 0 -sp; 0 1 0; sp 0 cp];
    q_cmd(:, k) = dcm2quat(Rx * Ry * C_eci2body(:, :, k)).';
end
for k = 2:N                         % keep quaternion sign continuous
    if dot(q_cmd(:, k), q_cmd(:, k-1)) < 0
        q_cmd(:, k) = -q_cmd(:, k);
    end
end

%% === Export for HIL / UI ===
export_dir = fullfile(fileparts(mfilename('fullpath')), "HIL_export");
if ~isfolder(export_dir)
    mkdir(export_dir);
end
t_iso = string(t, "yyyy-MM-dd'T'HH:mm:ss'Z'").';

attitude_cmd = table(t_iso, ts.', mode.', roll.', pitch.', zeros(N, 1), off_nadir.', ...
    q_cmd(1, :).', q_cmd(2, :).', q_cmd(3, :).', q_cmd(4, :).', ...
    'VariableNames', {'time_utc','t_s','mode','roll_deg','pitch_deg','yaw_deg', ...
                      'off_nadir_deg','q_w','q_x','q_y','q_z'});
writetable(attitude_cmd, fullfile(export_dir, "theos2_attitude_cmd.csv"));

pos_lla_sat = states(sat, "CoordinateFrame", "geographic");   % [lat deg; lon deg; alt m]
[az_gs, ~, ~] = aer(gs, sat);
orbit = table(t_iso, ts.', ...
    pos_eci_sat(1, :).', pos_eci_sat(2, :).', pos_eci_sat(3, :).', ...
    vel_eci_sat(1, :).', vel_eci_sat(2, :).', vel_eci_sat(3, :).', ...
    pos_ecef_sat(1, :).', pos_ecef_sat(2, :).', pos_ecef_sat(3, :).', ...
    vel_ecef_sat(1, :).', vel_ecef_sat(2, :).', vel_ecef_sat(3, :).', ...
    pos_lla_sat(1, :).', pos_lla_sat(2, :).', pos_lla_sat(3, :).', ...
    az_gs.', el_gs.', rng_gs.'/1e3, ...
    'VariableNames', {'time_utc','t_s', ...
        'x_eci_m','y_eci_m','z_eci_m','vx_eci_mps','vy_eci_mps','vz_eci_mps', ...
        'x_ecef_m','y_ecef_m','z_ecef_m','vx_ecef_mps','vy_ecef_mps','vz_ecef_mps', ...
        'lat_deg','lon_deg','alt_m','gs_az_deg','gs_el_deg','gs_range_km'});
writetable(orbit, fullfile(export_dir, "theos2_orbit.csv"));

oe = orbitalElements(sat);
mu_E = 3.986004418e14;              % [m^3/s^2]
n_rad = oe.MeanMotion * pi/180;     % [rad/s]
mission.satellite = "THEOS-2";
mission.tle = TLE_lines(2:3);
mission.orbital_elements = struct( ...
    'epoch_utc',            string(oe.Epoch, "yyyy-MM-dd'T'HH:mm:ss.SSS'Z'"), ...
    'semi_major_axis_m',    (mu_E / n_rad^2)^(1/3), ...
    'eccentricity',         oe.Eccentricity, ...
    'inclination_deg',      oe.Inclination, ...
    'raan_deg',             oe.RightAscensionOfAscendingNode, ...
    'arg_perigee_deg',      oe.ArgumentOfPeriapsis, ...
    'mean_anomaly_deg',     oe.MeanAnomaly, ...
    'mean_motion_deg_s',    oe.MeanMotion, ...
    'period_s',             oe.Period, ...
    'bstar',                oe.BStar);
mission.ground_station = struct('name', "TT&C", 'lat_deg', gs_lat, 'lon_deg', gs_long, ...
    'alt_m', gs_alt, 'min_elevation_deg', minElevation);
mission.scenario = struct( ...
    'start_utc',     string(start_time, "yyyy-MM-dd'T'HH:mm:ss'Z'"), ...
    'stop_utc',      string(stop_time,  "yyyy-MM-dd'T'HH:mm:ss'Z'"), ...
    'sample_time_s', sample_time, ...
    'aos_utc',       t_iso(k_aos), ...
    'los_utc',       t_iso(k_los), ...
    'slew_time_s',   slewTime);
mission.frames = struct( ...
    'eci',  "GCRF", 'ecef', "ITRF", ...
    'body', "nadir frame: z to Earth centre, y = -orbit normal, x ~ along-track", ...
    'euler', "pitch about body y, then roll about body x, yaw = 0", ...
    'quaternion', "scalar-first [w x y z], rotates ECI to body", ...
    'mode', "0 = nadir, 1 = slew, 2 = tracking TT&C");

fid = fopen(fullfile(export_dir, "theos2_mission.json"), "w");
fprintf(fid, "%s", jsonencode(mission, "PrettyPrint", true));
fclose(fid);
fprintf("Exported HIL files to %s\n", export_dir);

%% === Plots ===
margin = 60;                        % [s] nadir shown before/after slews
k_plot = max(1, k_aos - round((slewTime + margin)/dt)) : ...
         min(N, k_los + round((slewTime + margin)/dt));
tp = t(k_plot);
t_marks = [t(max(1, k_aos - round(slewTime/dt))), t(k_aos), ...
           t(k_los), t(min(N, k_los + round(slewTime/dt)))];

fig = figure(Position = [100 100 900 800]);
subplot(2,1,1);
plot(tp, el_gs(k_plot), 'LineWidth', 1.2); hold on;
yline(minElevation, '--r', 'Min elevation');
xline(t_marks, ':', 'Color', [0.5 0.5 0.5]);
ylabel('Elevation [deg]'); grid on;
title('THEOS-2 elevation from TT&C');

subplot(2,1,2);
plot(tp, off_nadir(k_plot), tp, roll(k_plot), tp, pitch(k_plot), 'LineWidth', 1.2); hold on;
xline(t_marks, ':', {'Slew start', 'AOS', 'LOS', 'Back to nadir'}, 'Color', [0.5 0.5 0.5]);
legend('Off-nadir', 'Roll', 'Pitch', 'Location', 'best');
xlabel('Time (UTC)'); ylabel('Angle from nadir [deg]'); grid on;
title('Euler angles relative to nadir: nadir \rightarrow track TT&C \rightarrow nadir');

exportgraphics(fig, fullfile(export_dir, "theos2_pointing.png"), 'Resolution', 300);
savefig(fig, fullfile(export_dir, "theos2_pointing.fig"));

%% === Local functions ===
function C = nadirDCM(r, v)
    z = -r / norm(r);
    y = cross(z, v);  y = y / norm(y);
    x = cross(y, z);
    C = [x.'; y.'; z.'];
end
