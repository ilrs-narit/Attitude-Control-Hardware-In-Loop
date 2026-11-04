clear; clc;

% 1. Simulation time settings (like GMAT epoch + propagate duration)
startTime  = datetime(2026, 11, 4, 0, 0, 0);   % Epoch [UTC]
duration   = days(7);                           % How long to propagate
sampleTime = 30;                                % Output step [s]
stopTime   = startTime + duration;

sc = satelliteScenario(startTime, stopTime, sampleTime);

% 2. Define your target orbital elements (Use your exact values)
a    = 6927.98 * 1e3;     % Semi-major axis (converted to meters)
e    = 1e-6;              % Eccentricity
inc  = 97.40;             % Inclination [deg]
raan = 78.50;             % RAAN [deg]
argp = 0;                 % Argument of Perigee [deg]
nu   = 0;                 % True Anomaly [deg]

% 3. Force model for the numerical propagator (set on the scenario, like GMAT ForceModel)
%    GravitationalPotentialModel: 'point-mass' | 'oblate-ellipsoid' (J2) | 'spherical-harmonics'
%    Also available: IncludeAtmosDrag, IncludeThirdBodyGravity, IncludeSRP
numericalPropagator(sc, 'ODESolver', 'ode113', ...
                    'GravitationalPotentialModel', 'oblate-ellipsoid');

% 4. Add the satellite using the numerical propagator
sat = satellite(sc, a, e, inc, raan, argp, nu, 'Name', 'TSC-P', ...
                'OrbitPropagator', 'numerical');

% 5. Get propagated states in inertial frame (GCRF), [m] and [m/s]
[r_ijk_all, v_ijk_all, t] = states(sat, 'CoordinateFrame', 'inertial');
N = numel(t);
t_hr = hours(t - t(1));   % Elapsed time [h]

v_viewer = satelliteScenarioViewer(sc);

% initial angle (Inertial Pointing Frame) from first propagated state
r0 = r_ijk_all(:, 1);
v0 = v_ijk_all(:, 1);
R_hat0 = r0/norm(r0);
W_hat0 = cross(r0,v0)/norm(cross(r0,v0));
S_hat0 = cross(W_hat0, R_hat0);
% Satellite attitude matrix, locked fixed relative to inertial space (ECI)
R_ECI2Body_Fixed = [R_hat0'; S_hat0'; W_hat0'];

% Assume camera boresight in Body Frame points along the initial negative radial axis (Body -X)
% At t = 0 this direction points straight down to Earth's center (Nadir)
cam_dir_Body = [-1; 0; 0];

pitch_error      = zeros(1, N);
pointing_dir_ECI = zeros(3, N);
raan_t           = zeros(1, N);

for i = 1:N
    r = r_ijk_all(:, i);
    v = v_ijk_all(:, i);

    R_hat = r/norm(r);
    h     = cross(r, v);
    W_hat = h/norm(h);
    S_hat = cross(W_hat, R_hat);

    R_ECI2LVLH_current  = [R_hat'; S_hat'; W_hat'];
    R_LVLH2Body_current = R_ECI2Body_Fixed * R_ECI2LVLH_current';

    [~, p_err, ~] = dcm2angle(R_LVLH2Body_current, 'ZYX');
    pitch_error(i) = rad2deg(p_err);

    % --- Compute actual camera pointing direction in inertial frame (ECI) ---
    pointing_dir_ECI(:, i) = R_ECI2Body_Fixed' * cam_dir_Body;

    % --- RAAN from node vector (check J2 drift vs GMAT) ---
    n_node = cross([0; 0; 1], h);
    raan_t(i) = mod(atan2d(n_node(2), n_node(1)), 360);
end

% Expected SSO drift ~ +0.9856 deg/day
fprintf('RAAN drift: %.4f deg over %.2f days (%.4f deg/day)\n', ...
        raan_t(end) - raan_t(1), days(duration), ...
        (raan_t(end) - raan_t(1)) / days(duration));

% === Plot pointing direction relative to Earth ===
fig = figure('Name', 'Camera Pointing (ECI)');
% Force a consistent light theme (avoids white figure + dark axes mismatch in dark mode)
if exist('theme', 'file')
    theme(fig, 'light');   % R2025a+
else
    set(fig, 'Color', 'w');
end
% 1. Draw reference Earth sphere at origin (0,0,0), radius 6378 km
[X, Y, Z] = sphere(40);
R_earth = 6378.137;
surf(X*R_earth, Y*R_earth, Z*R_earth, 'FaceColor', [0.7 0.8 1], 'EdgeColor', [0.5 0.5 0.5], 'FaceAlpha', 0.3);
hold on;

% 2. Plot satellite orbit path (in kilometers)
plot3(r_ijk_all(1,:)/1e3, r_ijk_all(2,:)/1e3, r_ijk_all(3,:)/1e3, 'b-', 'LineWidth', 1);

% 3. Draw camera pointing arrows over the first orbit only (12 arrows) to avoid clutter
mu = 3.986004418e14;
T_orbit = 2*pi*sqrt(a^3/mu);                          % Orbital period [s]
idx_first_orbit = find(seconds(t - t(1)) <= T_orbit);
arrow_idx = round(linspace(1, idx_first_orbit(end), 12));
for idx = arrow_idx
    sat_pos = r_ijk_all(:, idx)/1e3; % Satellite position (km)
    % Pointing direction vector, arrow scaled to 3000 km so direction is clearly visible
    arrow_dir = pointing_dir_ECI(:, idx) * 3000;

    quiver3(sat_pos(1), sat_pos(2), sat_pos(3), arrow_dir(1), arrow_dir(2), arrow_dir(3), ...
            'Color', 'r', 'LineWidth', 2, 'MaxHeadSize', 0.5);
end

grid on; axis equal; view(3);
xlabel('ECI X (km)'); ylabel('ECI Y (km)'); zlabel('ECI Z (km)');
title('Satellite Camera Pointing Direction (Inertial Frame View)');

% === Plot pitch error and RAAN vs time ===
fig2 = figure('Name', 'Time History');
if exist('theme', 'file')
    theme(fig2, 'light');
else
    set(fig2, 'Color', 'w');
end
subplot(2,1,1);
plot(t_hr, pitch_error, 'LineWidth', 1); grid on;
xlabel('Time [h]'); ylabel('Pitch error [deg]');
title('Pitch Error (LVLH vs Inertial-Fixed Body)');

subplot(2,1,2);
plot(t_hr/24, raan_t, 'LineWidth', 1.5); grid on;
xlabel('Time [day]'); ylabel('RAAN [deg]');
title('RAAN Drift (J2)');
