clear; clc;

a = 6927.98 * 1e3;
ecc = 1e-06;
incl = 97.40;
raan = 78.50;
argp = 0;
nu = 180;

startTime = datetime(2026, 11, 4, 4, 30, 0);
duration  = hours(10);
sampleTime = 30;
stopTime = startTime + duration;

% === scenario viewer ===
sc = satelliteScenario(startTime, stopTime, sampleTime);

numericalPropagator(sc, 'ODESolver', 'ode45', 'GravitationalPotentialModel', 'oblate-ellipsoid');

sat = satellite(sc, a, ecc, incl, raan, argp, nu, 'Name', 'TSC-P', 'OrbitPropagator', 'numerical');

[r_ijk_all, v_ijk_all, t] = states(sat, 'CoordinateFrame', 'inertial');
N = numel(t);
t_hr = hours(t - t(1));

v_viwer = satelliteScenarioViewer(sc);

% === 2D ground track (like GMAT GroundTrackPlot) ===
r_ecef = states(sat, 'CoordinateFrame', 'ecef');   % Earth-fixed position [m]
lla    = ecef2lla(r_ecef');                       % [lat lon alt]

% Break the line where track wraps at +/-180 deg longitude (avoid lines across the map)
lat_plot = lla(:,1);
lon_plot = lla(:,2);
wrap_idx = find(abs(diff(lon_plot)) > 180);
for k = numel(wrap_idx):-1:1
    j = wrap_idx(k);
    lat_plot = [lat_plot(1:j); NaN; lat_plot(j+1:end)];
    lon_plot = [lon_plot(1:j); NaN; lon_plot(j+1:end)];
end

figure('Name', 'Ground Track');
geoplot(lat_plot, lon_plot, 'b-', 'LineWidth', 1.5);
hold on;
geoplot(lla(1,1), lla(1,2), 'go', 'MarkerSize', 8, 'LineWidth', 2);     % start
geoplot(lla(end,1), lla(end,2), 'rs', 'MarkerSize', 8, 'LineWidth', 2); % end
geobasemap('topographic');                         % or 'satellite', 'streets', ...
title(sprintf('Ground Track: %s to %s', string(startTime), string(stopTime)));
legend('Track', 'Start', 'End');




