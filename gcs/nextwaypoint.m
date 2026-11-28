% function nextWaypoint()
% clear; clc;
% 
% % Constants
% v = 5;                  % UGV linear speed (m/s)
% r = 5;                % Circle radius (meters)
% pause_interval = 5;    % Time interval for measurements (seconds)
% total_time = 50;       % Max navigation time (seconds)
% sigma_e = 1e-6;         % Sensor noise standard deviation (kg/m^3)
% b = 1e-4;               % Sensor bias (kg/m^3)
% epsilon = 0.01;         % Perturbation for Gramian computation
% t0 = -20;              % Initial time (seconds)
% 
% 
% % Read initial measurements from CSV
% measurements = read_measurements('initial_measurements.csv', false);
% 
% % Set reference point to the computed center of the circle
% [lat0, lon0] = compute_circle_center(measurements);
% 
% % Convert all measurements to Cartesian coordinates
% cartesian_measurements = zeros(size(measurements));
% for i = 1:size(measurements,1)
%     [cartesian_measurements(i,1), cartesian_measurements(i,2)] = latlon_to_cartesian(measurements(i,1), measurements(i,2), lat0, lon0);
%     cartesian_measurements(i,3) = measurements(i,3); % Time
%     cartesian_measurements(i,4) = measurements(i,4); % Methane ppm
% end
% 
% % Convert first measurement's lat/lon to Cartesian (ENU) coordinates for x0, y0
% [x0, y0] = latlon_to_cartesian(measurements(1,1), measurements(1,2), lat0, lon0);
% 
% % Calculate initial angle and angular speed
% theta0 = atan2(y0, x0);
% omega = v / r;          % Angular speed (rad/s)
% 
% 
% % Display initial measurements
% disp('Initial Measurements:');
% disp(measurements);
% 
% % Plot initial measurements
% plotLocations(cartesian_measurements(:,1:2), []);
% 
% % Initial parameter estimation
% initial_guess = [0, 0, 1, 25]; % [x_s, y_s, mu, k]
% [theta_hat, mu_hat, k_hat] = estimate_parameters(cartesian_measurements, initial_guess, t0, sigma_e);
% disp('Initial Estimated Parameters:');
% disp(['theta_hat: ', mat2str(theta_hat)]);
% disp(['mu_hat: ', num2str(mu_hat)]);
% disp(['k_hat: ', num2str(k_hat)]);
% 
% % Initialize matrices for EMGR
% A = [];
% last_gramian = zeros(2,2);
% time_last = cartesian_measurements(end,3);
% location_algo_start = cartesian_measurements(end,1:2);
% 
% % Compute initial A
% for index = 1:size(cartesian_measurements,1)
%     a = estimate_a(cartesian_measurements(index,3), cartesian_measurements(index,1:2), theta_hat, k_hat, t0);
%     a = round(a, 15);
%     A = [A; a];
%     if index > 1
%         [theta_hat, mu_hat, k_hat] = estimate_parameters(cartesian_measurements(1:index,:), [theta_hat; mu_hat; k_hat], t0, sigma_e);
%         disp('Updated Parameters:');
%         disp(['theta_hat: ', mat2str(theta_hat)]);
%         disp(['mu_hat: ', mat2str(mu_hat)]);
%         disp(['k_hat: ', mat2str(k_hat)]);
%     end
% end
% 
% % Compute initial Gramian
% [sensor_plus_x, sensor_minus_x, sensor_plus_y, sensor_minus_y] = get_perturbed_readings(...
%     location_algo_start(1), location_algo_start(2), epsilon, time_last, mu_hat, b, sigma_e, theta_hat, k_hat, t0);
% phi_epsilon = [sensor_plus_x - sensor_minus_x; sensor_plus_y - sensor_minus_y];
% last_gramian = calculate_single_step_gramian(phi_epsilon, epsilon);
% 
% % Navigation loop
% tic;
% del_criteria = norm(location_algo_start - theta_hat);
% delT = 5;
% theta_deg = 50;
% distance_travelled = 0;
% random_seed = 42;
% 
% disp('Starting navigation toward source...');
% first_point_plotted = false;
% last_row_count = size(cartesian_measurements, 1);
% 
% while del_criteria > 3
%     time = cartesian_measurements(:,3);
%     locations = cartesian_measurements(:,1:2);
%     concentrations = cartesian_measurements(:,4);
%     last_point = locations(end,:);
%     last_time = time(end);
% 
%     % Get possible next points
%     [all_next_points, next_radius] = possible_points(last_point, v, delT, theta_deg, del_criteria, theta_hat, concentrations(end));
% 
%     % Evaluate points using Gramian
%     det_gramian = [];
%     min_svd_gramian = [];
%     meas_temp = zeros(length(all_next_points),4);
%     for r = 1:length(all_next_points)
%         next_point = all_next_points(r,:);
%         [sensor_plus_x, sensor_minus_x, sensor_plus_y, sensor_minus_y] = get_perturbed_readings(...
%             next_point(1), next_point(2), epsilon, last_time + delT, mu_hat, b, sigma_e, theta_hat, k_hat, t0);
%         phi_epsilon = [sensor_plus_x - sensor_minus_x; sensor_plus_y - sensor_minus_y];
%         gramian_temp = calculate_single_step_gramian(phi_epsilon, epsilon) + last_gramian;
%         det_gramian = [det_gramian; det(gramian_temp)];
%         svd_gramian_temp = svd(gramian_temp);
%         min_svd_gramian = [min_svd_gramian; 1/min(svd_gramian_temp)];
% 
%         next_point_a = estimate_a(last_time + delT, next_point, theta_hat, k_hat, t0);
%         meas_temp(r,:) = [next_point(1), next_point(2), last_time + delT, next_point_a(1)];
%     end
% 
%     % Select next point
%     B = min_svd_gramian < 1/1e-15;
%     current_point_a = estimate_a(last_time, last_point, theta_hat, k_hat, t0);
%     dy = meas_temp(:,4) - current_point_a(1);
%     valid_indices = find(B);
%     if ~isempty(valid_indices)
%         filtered_svd_gramian = min_svd_gramian(valid_indices) .* (-dy(valid_indices));
%         [~, select_index] = min(filtered_svd_gramian);
%         next_chosen_point = all_next_points(valid_indices(select_index), :);
%         disp('Next chosen point (min svd):');
%         disp(next_chosen_point);
%     else
%         [~, select_index] = max(-log(real(det_gramian)) .* dy);
%         next_chosen_point = all_next_points(select_index, :);
%         disp('Next chosen point (max -log(det)):');
%         disp(next_chosen_point);
%     end
%     % Convert next chosen point to geographic coordinates
%     [next_lat, next_lon] = cartesian_to_latlon(next_chosen_point(1), next_chosen_point(2), lat0, lon0);
%     disp(['Next chosen point (geographic): (lat: ', num2str(next_lat, '%.6f'), ', lon: ', num2str(next_lon, '%.6f'), ')']);
%     % Save geographic coordinates to CSV
%     save_geo_coordinates('next_points_geo.csv', next_lat, next_lon);
% 
%     % Wait for new measurement in initial_measurements.csv
%     disp('Waiting for new measurement in initial_measurements.csv...');
%     timeout = 300;
%     poll_interval = 1;
%     start_time = tic;
%     new_measurement_found = false;
%     while ~new_measurement_found
%         if toc(start_time) > timeout
%             error('Timeout: No new measurement received within %d seconds', timeout);
%         end
%         try
%             data = readmatrix('initial_measurements.csv');
%             if size(data, 1) > last_row_count
%                 new_measurement_found = true;
%                 last_row_count = size(data, 1);
%                 disp('New measurement received.');
%             end
%         catch e
%             disp(['Error reading CSV: ', e.message]);
%         end
%         pause(poll_interval);
%     end
% 
%     % Process the new measurement
%     latest_measurement = read_measurements('initial_measurements.csv', true);
%     [x, y] = latlon_to_cartesian(latest_measurement(1), latest_measurement(2), lat0, lon0);
%     t = latest_measurement(3);
%     concentration = latest_measurement(4);
%     cartesian_measurements = [cartesian_measurements; x, y, t, concentration];
% 
%     % Plot immediately after getting the first next chosen point
%     if ~first_point_plotted
%         plotLocations(cartesian_measurements(1:end-1,1:2), cartesian_measurements(end,1:2));
%         %
%         % disp('First next chosen point plotted. Press any key to continue...');
%         %pause;
%         first_point_plotted = true;
%     end
% 
%     % Update parameters
%     [theta_hat, mu_hat, k_hat] = estimate_parameters(cartesian_measurements, [theta_hat; mu_hat; k_hat], t0, sigma_e);
% 
%     % Update A and Gramian
%     a = estimate_a(t, next_chosen_point, theta_hat, k_hat, t0);
%     A = [A; a];
% 
%     [sensor_plus_x, sensor_minus_x, sensor_plus_y, sensor_minus_y] = get_perturbed_readings(...
%         next_chosen_point(1), next_chosen_point(2), epsilon, t, mu_hat, b, sigma_e, theta_hat, k_hat, t0);
%     phi_epsilon = [sensor_plus_x - sensor_minus_x; sensor_plus_y - sensor_minus_y];
%     last_gramian = calculate_single_step_gramian(phi_epsilon, epsilon);
% 
%     % Update criteria
%     distance_travelled = distance_travelled + next_radius;
%     del_criteria = norm(next_chosen_point - theta_hat);
% 
%     disp('Updated Parameters and Criteria:');
%     disp(['theta_hat: ', mat2str(theta_hat)]);
%     disp(['mu_hat: ', num2str(mu_hat)]);
%     disp(['k_hat: ', num2str(k_hat)]);
%     disp(['del_criteria: ', num2str(del_criteria)]);
% end
% 
% % Write stop command to next_points_geo.csv
% write_stop_command('next_points_geo.csv');
% disp('Algorithm converged. Wrote stop command to next_points_geo.csv');
% 
% % Final results
% total_time_taken = toc;
% disp('Total system time for convergence:');
% disp(total_time_taken);
% disp('Distance travelled:');
% disp(distance_travelled);
% disp('Estimated source:');
% disp(theta_hat);
% 
% % Save results
% filename = 'ugv_results.csv';
% method = 'EMGR';
% source_estimation_error = NaN;
% write_simulation_results_to_csv(filename, method, random_seed, total_time_taken, distance_travelled, source_estimation_error);
% 
% end
% 
% function measurements = read_measurements(filename, read_latest)
%     max_attempts = 3;
%     for attempt = 1:max_attempts
%         try
%             if ~isfile(filename)
%                 error('Measurements file %s does not exist', filename);
%             end
%             data = readmatrix(filename);
%             if isempty(data)
%                 error('Measurements file %s is empty', filename);
%             end
%             if size(data, 2) ~= 4
%                 error('Measurements file %s must have 4 columns: Latitude, Longitude, Time, Methane_ppm', filename);
%             end
%             if read_latest
%                 measurements = data(end, :);
%             else
%                 measurements = data;
%             end
%             return;
%         catch e
%             if attempt == max_attempts
%                 error('Failed to read %s after %d attempts: %s', filename, max_attempts, e.message);
%             end
%             pause(0.1);
%         end
%     end
% end
% 
% % Function to compute circle center from measurements
% function [lat0, lon0] = compute_circle_center(measurements)
%     latitudes = measurements(:,1);
%     longitudes = measurements(:,2);
%     lat0 = mean(latitudes);
%     lon0 = mean(longitudes);
% end
% 
% % Function to convert lat/lon to Cartesian (ENU)
% function [x, y] = latlon_to_cartesian(lat, lon, lat0, lon0)
%     wgs84 = wgs84Ellipsoid('meter');
%     [x, y, ~] = geodetic2enu(lat, lon, 0, lat0, lon0, 0, wgs84Ellipsoid);
% end
% 
% % Function to convert Cartesian (ENU) to lat/lon
% function [lat, lon] = cartesian_to_latlon(x, y, lat0, lon0)
%     wgs84 = wgs84Ellipsoid('meter');
%     [lat, lon, ~] = enu2geodetic(x, y, 0, lat0, lon0, 0, wgs84Ellipsoid);
% end
% 
% % Function to save geographic coordinates to CSV
% function save_geo_coordinates(filename, lat, lon)
%     lat = double(lat);
%     lon = double(lon);
%     formatted_line = sprintf('%.8f,%.8f\n', lat, lon);
%     fid = fopen(filename, 'a', 'n', 'UTF-8');
%     if fid == -1
%         error('Failed to open file %s for writing', filename);
%     end
%     fprintf(fid, formatted_line);
%     fclose(fid);
% end
% 
% % Function to write stop command to CSV
% function write_stop_command(filename)
%     fid = fopen(filename, 'a', 'n', 'UTF-8');
%     if fid == -1
%         error('Failed to open file %s for writing', filename);
%     end
%     fprintf(fid, 'stop\n');
%     fclose(fid);
% end
% 
% % Function for joint MLE of theta, mu, k
% function [theta_hat, mu_hat, k_hat] = estimate_parameters(data, initial_guess, t0, sigma_e)
%     x_data = data(:,1);
%     y_data = data(:,2);
%     t_data = data(:,3);
%     z_data = data(:,4); % Methane ppm
%     p = size(data,1);
% 
%     theta = optimvar('theta', 2, 'LowerBound', [-250, -250], 'UpperBound', [250, 250]);
%     mu = optimvar('mu', 1, 'LowerBound', 0);
%     k = optimvar('k', 1, 'LowerBound', 0);
% 
%     circleConstraint = theta(1)^2 + theta(2)^2 <= 250^2;
% 
%     obj = fcn2optimexpr(@(theta, mu, k) objfun_mle(z_data, theta, mu, k, x_data, y_data, t_data, t0, p, sigma_e), ...
%         theta, mu, k);
%     prob = optimproblem('Objective', -obj);
%     prob.Constraints.circleCon = circleConstraint;
% 
%     x0.theta = initial_guess(1:2);
%     x0.mu = initial_guess(3);
%     x0.k = initial_guess(4);
% 
%     options = optimoptions('fmincon', 'Algorithm', 'sqp', 'OptimalityTolerance', 1e-6, 'Display', 'off');
%     [sol, ~] = solve(prob, x0, 'Options', options);
%     theta_hat = sol.theta;
%     mu_hat = sol.mu;
%     k_hat = sol.k;
% end
% 
% % MLE objective function
% function val = objfun_mle(z, theta, mu, k, x_data, y_data, t_data, t0, p, sigma_e)
%     a = zeros(p, 1);
%     for i = 1:p
%         distance = sqrt((x_data(i) - theta(1))^2 + (y_data(i) - theta(2))^2);
%         if distance == 0
%             a(i) = Inf;
%         else
%             a(i) = (mu / (4 * pi * k * distance)) * erfc(distance / (2 * sqrt(k * (t_data(i) - t0))));
%         end
%     end
%     residuals = z - a;
%     val = -sum(residuals.^2) / (2 * sigma_e^2);
% end
% 
% % Function to compute a (measurement model)
% function a = estimate_a(t, rt, rho, k, t0)
%     chi = rho(1);
%     v = rho(2);
%     r_t_norm = sqrt((rt(1) - chi)^2 + (rt(2) - v)^2);
%     a = [(1 / (4 * pi * k * r_t_norm)) * erfc(r_t_norm / (2 * sqrt(k * (t - t0)))), 1];
% end
% 
% % Function to get perturbed sensor readings
% function [sensor_plus_x, sensor_minus_x, sensor_plus_y, sensor_minus_y] = get_perturbed_readings(...
%         x, y, epsilon, time, mu, b, sigma_e, theta_hat, k, t0)
%     X_temp = [mu; b];
%     plus_x_point = [x + epsilon, y];
%     a_plus_x = estimate_a(time, plus_x_point, theta_hat, k, t0);
%     a_plus_x = round(a_plus_x, 15);
%     sensor_plus_x = (a_plus_x * X_temp) + (sigma_e * randn());
% 
%     minus_x_point = [x - epsilon, y];
%     a_minus_x = estimate_a(time, minus_x_point, theta_hat, k, t0);
%     a_minus_x = round(a_minus_x, 15);
%     sensor_minus_x = (a_minus_x * X_temp) + (sigma_e * randn());
% 
%     plus_y_point = [x, y + epsilon];
%     a_plus_y = estimate_a(time, plus_y_point, theta_hat, k, t0);
%     a_plus_y = round(a_plus_y, 15);
%     sensor_plus_y = (a_plus_y * X_temp) + (sigma_e * randn());
% 
%     minus_y_point = [x, y - epsilon];
%     a_minus_y = estimate_a(time, minus_y_point, theta_hat, k, t0);
%     a_minus_y = round(a_minus_y, 15);
%     sensor_minus_y = (a_minus_y * X_temp) + (sigma_e * randn());
% end
% 
% % Function to calculate single-step Gramian
% function gramian = calculate_single_step_gramian(phi_epsilon, epsilon)
%     gramian = (1 / (4 * epsilon^2)) * (phi_epsilon * phi_epsilon');
% end
% 
% % Function to compute possible next points
% function [points, radius] = possible_points(center, velocity, delT, theta_deg, estimated_err, source, conc)
%     t_accel = delT/2;
%     accel = velocity / t_accel;
%     distance_to_source = sqrt((source(1) - center(1))^2 + (source(2) - center(2))^2);
% 
%     if distance_to_source >= 0.5
%         radius = 0.5;
%     else 
%         radius = 0.5 * (1/conc);
%     end
%     theta_rad = theta_deg * pi / 180;
%     points = [];
%     angles = 0:theta_rad:2*pi;
% 
%     for k = 1:length(angles)
%         angle = angles(k);
%         x = center(1) + radius * cos(angle);
%         y = center(2) + radius * sin(angle);
%         if sqrt((x)^2 + (y)^2) < 5
%             points = [points; x, y];
%         end
%     end
% end
% 
% % Function to plot locations
% function plotLocations(initial_locs, nav_locs)
%     figure;
%     if ~isempty(initial_locs)
%         scatter(initial_locs(:,1), initial_locs(:,2), 10, '*', ...
%                 'MarkerEdgeColor', 'r', ...
%                 'DisplayName', 'Initial Measurements');
%         hold on;
%     end
%     if ~isempty(nav_locs)
%         scatter(nav_locs(:,1), nav_locs(:,2), 10, 'o', 'Filled', ...
%                 'MarkerEdgeColor', 'b', ...
%                 'MarkerFaceColor', 'b', ...
%                 'DisplayName', 'Navigation Points');
%     end
%     grid_x = -300:100:300;
%     grid_y = -300:100:300;
%     for x = grid_x
%         plot([x x], [-300 300], 'k:', 'LineWidth', 0.5, 'HandleVisibility', 'off');
%     end
%     for y = grid_y
%         plot([-300 300], [y y], 'k:', 'LineWidth', 0.5, 'HandleVisibility', 'off');
%     end
%     axis([-300 300 -300 300]);
%     axis equal;
%     xlabel('X Coordinate (m)');
%     ylabel('Y Coordinate (m)');
%     title('UGV Trajectory using EMGR');
%     grid on;
%     if ~isempty(initial_locs) || ~isempty(nav_locs)
%         legend('show');
%     end
%     hold off;
% end
% 
% % Function to write results to CSV
% function write_simulation_results_to_csv(filename, method, random_seed, total_time, total_distance, source_estimation_error)
%     file_exists = isfile(filename);
%     fid = fopen(filename, 'a');
%     if ~file_exists
%         fprintf(fid, 'Method,Random_Seed,Total_Time_Taken,Total_Distance_Travelled,Source_Estimation_Error\n');
%     end
%     fprintf(fid, '%s,%d,%.4f,%.4f,%.4f\n', ...
%         method, random_seed, total_time, total_distance, source_estimation_error);
%     fclose(fid);
% end



clear;
clc;

% Constants
v = 5;                  % UGV linear speed (m/s)
r = 5;                % Circle radius (meters)
pause_interval = 5;    % Time interval for measurements (seconds)
total_time = 50;       % Max navigation time (seconds)
sigma_e = 1e-6;         % Sensor noise standard deviation (kg/m^3)
b = 1e-4;               % Sensor bias (kg/m^3)
epsilon = 0.01;         % Perturbation for Gramian computation
t0 = -20;              % Initial time (seconds)

% Function to read measurements from CSV (no headers)
function measurements = read_measurements(filename, read_latest)
    max_attempts = 3;
    for attempt = 1:max_attempts
        try
            if ~isfile(filename)
                error('Measurements file %s does not exist', filename);
            end
            data = readmatrix(filename);
            if isempty(data)
                error('Measurements file %s is empty', filename);
            end
            if size(data, 2) ~= 4
                error('Measurements file %s must have 4 columns: Latitude, Longitude, Time, Methane_ppm', filename);
            end
            if read_latest
                measurements = data(end, :);
            else
                measurements = data;
            end
            return;
        catch e
            if attempt == max_attempts
                error('Failed to read %s after %d attempts: %s', filename, max_attempts, e.message);
            end
            pause(0.1);
        end
    end
end

% Function to compute circle center from measurements
function [lat0, lon0] = compute_circle_center(measurements)
    latitudes = measurements(:,1);
    longitudes = measurements(:,2);
    lat0 = mean(latitudes);
    lon0 = mean(longitudes);
end

% Function to convert lat/lon to Cartesian (ENU)
function [x, y] = latlon_to_cartesian(lat, lon, lat0, lon0)
    [x, y, ~] = geodetic2enu(lat, lon, 0, lat0, lon0, 0, wgs84Ellipsoid);
end

% Function to convert Cartesian (ENU) to lat/lon
function [lat, lon] = cartesian_to_latlon(x, y, lat0, lon0)
    [lat, lon, ~] = enu2geodetic(x, y, 0, lat0, lon0, 0, wgs84Ellipsoid);
end

% Function to save geographic coordinates to CSV
function save_geo_coordinates(filename, lat, lon)
    lat = double(lat);
    lon = double(lon);
    formatted_line = sprintf('%.8f,%.8f\n', lat, lon);
    fid = fopen(filename, 'a', 'n', 'UTF-8');
    if fid == -1
        error('Failed to open file %s for writing', filename);
    end
    fprintf(fid, formatted_line);
    fclose(fid);
end

% Function to write stop command to CSV
function write_stop_command(filename)
    fid = fopen(filename, 'a', 'n', 'UTF-8');
    if fid == -1
        error('Failed to open file %s for writing', filename);
    end
    fprintf(fid, 'stop\n');
    fclose(fid);
end

% Read initial measurements from CSV
measurements = read_measurements('initial_measurements.csv', false);

% --- NEW: set up a second log for all generated waypoints ---
all_wp_file = 'all_waypoints.csv';
if isfile(all_wp_file); delete(all_wp_file); end
fid = fopen(all_wp_file, 'w', 'n', 'UTF-8');
fprintf(fid, 'Latitude,Longitude\n');  % optional header
fclose(fid);


% Set reference point to the computed center of the circle
[lat0, lon0] = compute_circle_center(measurements);

% Convert all measurements to Cartesian coordinates
cartesian_measurements = zeros(size(measurements));
for i = 1:size(measurements,1)
    [cartesian_measurements(i,1), cartesian_measurements(i,2)] = latlon_to_cartesian(measurements(i,1), measurements(i,2), lat0, lon0);
    cartesian_measurements(i,3) = measurements(i,3); % Time
    cartesian_measurements(i,4) = measurements(i,4); % Methane ppm
end

% Convert first measurement's lat/lon to Cartesian (ENU) coordinates for x0, y0
[x0, y0] = latlon_to_cartesian(measurements(1,1), measurements(1,2), lat0, lon0);

% Calculate initial angle and angular speed
theta0 = atan2(y0, x0);
omega = v / r;          % Angular speed (rad/s)

% Function for joint MLE of theta, mu, k
function [theta_hat, mu_hat, k_hat] = estimate_parameters(data, initial_guess, t0, sigma_e)
    x_data = data(:,1);
    y_data = data(:,2);
    t_data = data(:,3);
    z_data = data(:,4); % Methane ppm
    p = size(data,1);
    
    theta = optimvar('theta', 2, 'LowerBound', [-250, -250], 'UpperBound', [250, 250]);
    mu = optimvar('mu', 1, 'LowerBound', 0);
    k = optimvar('k', 1, 'LowerBound', 0);
    
    circleConstraint = theta(1)^2 + theta(2)^2 <= 250^2;
    
    obj = fcn2optimexpr(@(theta, mu, k) objfun_mle(z_data, theta, mu, k, x_data, y_data, t_data, t0, p, sigma_e), ...
        theta, mu, k);
    prob = optimproblem('Objective', -obj);
    prob.Constraints.circleCon = circleConstraint;
    
    x0.theta = initial_guess(1:2);
    x0.mu = initial_guess(3);
    x0.k = initial_guess(4);
    
    options = optimoptions('fmincon', 'Algorithm', 'sqp', 'OptimalityTolerance', 1e-6, 'Display', 'off');
    [sol, ~] = solve(prob, x0, 'Options', options);
    theta_hat = sol.theta;
    mu_hat = sol.mu;
    k_hat = sol.k;
end

% MLE objective function
function val = objfun_mle(z, theta, mu, k, x_data, y_data, t_data, t0, p, sigma_e)
    a = zeros(p, 1);
    for i = 1:p
        distance = sqrt((x_data(i) - theta(1))^2 + (y_data(i) - theta(2))^2);
        if distance == 0
            a(i) = Inf;
        else
            a(i) = (mu / (4 * pi * k * distance)) * erfc(distance / (2 * sqrt(k * (t_data(i) - t0))));
        end
    end
    residuals = z - a;
    val = -sum(residuals.^2) / (2 * sigma_e^2);
end

% Function to compute a (measurement model)
function a = estimate_a(t, rt, rho, k, t0)
    chi = rho(1);
    v = rho(2);
    r_t_norm = sqrt((rt(1) - chi)^2 + (rt(2) - v)^2);
    a = [(1 / (4 * pi * k * r_t_norm)) * erfc(r_t_norm / (2 * sqrt(k * (t - t0)))), 1];
end

% Function to get perturbed sensor readings
function [sensor_plus_x, sensor_minus_x, sensor_plus_y, sensor_minus_y] = get_perturbed_readings(...
        x, y, epsilon, time, mu, b, sigma_e, theta_hat, k, t0)
    X_temp = [mu; b];
    plus_x_point = [x + epsilon, y];
    a_plus_x = estimate_a(time, plus_x_point, theta_hat, k, t0);
    a_plus_x = round(a_plus_x, 15);
    sensor_plus_x = (a_plus_x * X_temp) + (sigma_e * randn());
    
    minus_x_point = [x - epsilon, y];
    a_minus_x = estimate_a(time, minus_x_point, theta_hat, k, t0);
    a_minus_x = round(a_minus_x, 15);
    sensor_minus_x = (a_minus_x * X_temp) + (sigma_e * randn());
    
    plus_y_point = [x, y + epsilon];
    a_plus_y = estimate_a(time, plus_y_point, theta_hat, k, t0);
    a_plus_y = round(a_plus_y, 15);
    sensor_plus_y = (a_plus_y * X_temp) + (sigma_e * randn());
    
    minus_y_point = [x, y - epsilon];
    a_minus_y = estimate_a(time, minus_y_point, theta_hat, k, t0);
    a_minus_y = round(a_minus_y, 15);
    sensor_minus_y = (a_minus_y * X_temp) + (sigma_e * randn());
end

% Function to calculate single-step Gramian
function gramian = calculate_single_step_gramian(phi_epsilon, epsilon)
    gramian = (1 / (4 * epsilon^2)) * (phi_epsilon * phi_epsilon');
end

% Function to compute possible next points
function [points, radius] = possible_points(center, velocity, delT, theta_deg, estimated_err, source, conc)
    t_accel = delT/2;
    accel = velocity / t_accel;
    distance_to_source = sqrt((source(1) - center(1))^2 + (source(2) - center(2))^2);
    disp("CENTER");
    disp(center);
    disp("DISTANCE TO SOURCE ESTIMATED");
    disp(distance_to_source);
    if distance_to_source >= 0.6
        radius = 0.6;
    else 
        radius = 0.6 * (1/conc);
    end
    theta_rad = theta_deg * pi / 180;
    points = [];
    angles = 0:theta_rad:2*pi;
    
    for k = 1:length(angles)
        angle = angles(k);
        x = center(1) + radius * cos(angle);
        y = center(2) + radius * sin(angle);
        if sqrt((x)^2 + (y)^2) < 6 % radius mightnot be in perfect 5 metre circle
            points = [points; x, y];
        end
    end
end

% Function to plot locations
function plotLocations(initial_locs, nav_locs)
    figure;
    if ~isempty(initial_locs)
        scatter(initial_locs(:,1), initial_locs(:,2), 10, '*', ...
                'MarkerEdgeColor', 'r', ...
                'DisplayName', 'Initial Measurements');
        hold on;
    end
    if ~isempty(nav_locs)
        scatter(nav_locs(:,1), nav_locs(:,2), 10, 'o', 'Filled', ...
                'MarkerEdgeColor', 'b', ...
                'MarkerFaceColor', 'b', ...
                'DisplayName', 'Navigation Points');
    end
    grid_x = -300:100:300;
    grid_y = -300:100:300;
    for x = grid_x
        plot([x x], [-300 300], 'k:', 'LineWidth', 0.5, 'HandleVisibility', 'off');
    end
    for y = grid_y
        plot([-300 300], [y y], 'k:', 'LineWidth', 0.5, 'HandleVisibility', 'off');
    end
    axis([-300 300 -300 300]);
    axis equal;
    xlabel('X Coordinate (m)');
    ylabel('Y Coordinate (m)');
    title('UGV Trajectory using EMGR');
    grid on;
    if ~isempty(initial_locs) || ~isempty(nav_locs)
        legend('show');
    end
    hold off;
end

% Function to write results to CSV
function write_simulation_results_to_csv(filename, method, random_seed, total_time, total_distance, source_estimation_error)
    file_exists = isfile(filename);
    fid = fopen(filename, 'a');
    if ~file_exists
        fprintf(fid, 'Method,Random_Seed,Total_Time_Taken,Total_Distance_Travelled,Source_Estimation_Error\n');
    end
    fprintf(fid, '%s,%d,%.4f,%.4f,%.4f\n', ...
        method, random_seed, total_time, total_distance, source_estimation_error);
    fclose(fid);
end

% Display initial measurements
disp('Initial Measurements:');
disp(measurements);

% Plot initial measurements
plotLocations(cartesian_measurements(:,1:2), []);

% Initial parameter estimation
initial_guess = [0, 0, 1, 25]; % [x_s, y_s, mu, k]
[theta_hat, mu_hat, k_hat] = estimate_parameters(cartesian_measurements, initial_guess, t0, sigma_e);
disp('Initial Estimated Parameters:');
disp(['theta_hat: ', mat2str(theta_hat)]);
disp(['mu_hat: ', num2str(mu_hat)]);
disp(['k_hat: ', num2str(k_hat)]);

% Initialize matrices for EMGR
A = [];
last_gramian = zeros(2,2);
time_last = cartesian_measurements(end,3);
location_algo_start = cartesian_measurements(end,1:2);

% Compute initial A
for index = 1:size(cartesian_measurements,1)
    a = estimate_a(cartesian_measurements(index,3), cartesian_measurements(index,1:2), theta_hat, k_hat, t0);
    a = round(a, 15);
    A = [A; a];
    if index > 1
        [theta_hat, mu_hat, k_hat] = estimate_parameters(cartesian_measurements(1:index,:), [theta_hat; mu_hat; k_hat], t0, sigma_e);
        disp('Updated Parameters:');
        disp(['theta_hat: ', mat2str(theta_hat)]);
        disp(['mu_hat: ', mat2str(mu_hat)]);
        disp(['k_hat: ', mat2str(k_hat)]);
    end
end

% Compute initial Gramian
[sensor_plus_x, sensor_minus_x, sensor_plus_y, sensor_minus_y] = get_perturbed_readings(...
    location_algo_start(1), location_algo_start(2), epsilon, time_last, mu_hat, b, sigma_e, theta_hat, k_hat, t0);
phi_epsilon = [sensor_plus_x - sensor_minus_x; sensor_plus_y - sensor_minus_y];
last_gramian = calculate_single_step_gramian(phi_epsilon, epsilon);

% Navigation loop
tic;
del_criteria = norm(location_algo_start - theta_hat);
delT = 5;
theta_deg = 50;
distance_travelled = 0;
random_seed = 42;

disp('Starting navigation toward source...');
first_point_plotted = false;
last_row_count = size(cartesian_measurements, 1);

while del_criteria > 6
    time = cartesian_measurements(:,3);
    locations = cartesian_measurements(:,1:2);
    concentrations = cartesian_measurements(:,4);
    last_point = locations(end,:);
    last_time = time(end);
    
    % Get possible next points
    [all_next_points, next_radius] = possible_points(last_point, v, delT, theta_deg, del_criteria, theta_hat, concentrations(end));
    
    disp("ALL NEXT POINTS");
    disp(all_next_points);
    % Evaluate points using Gramian
    det_gramian = [];
    min_svd_gramian = [];
    meas_temp = zeros(length(all_next_points),4);
    for r = 1:length(all_next_points)
        next_point = all_next_points(r,:);
        [sensor_plus_x, sensor_minus_x, sensor_plus_y, sensor_minus_y] = get_perturbed_readings(...
            next_point(1), next_point(2), epsilon, last_time + delT, mu_hat, b, sigma_e, theta_hat, k_hat, t0);
        phi_epsilon = [sensor_plus_x - sensor_minus_x; sensor_plus_y - sensor_minus_y];
        gramian_temp = calculate_single_step_gramian(phi_epsilon, epsilon) + last_gramian;
        det_gramian = [det_gramian; det(gramian_temp)];
        svd_gramian_temp = svd(gramian_temp);
        min_svd_gramian = [min_svd_gramian; 1/min(svd_gramian_temp)];
        
        next_point_a = estimate_a(last_time + delT, next_point, theta_hat, k_hat, t0);
        meas_temp(r,:) = [next_point(1), next_point(2), last_time + delT, next_point_a(1)];
    end
    
   %  % Select next point
   %  B = min_svd_gramian < 1/1e-15;
   %  current_point_a = estimate_a(last_time, last_point, theta_hat, k_hat, t0);
   %  current_point_a = round(current_point_a, 15);
   % % dy = meas_temp(:,4) - current_point_a(1);
   %  dy = meas_temp(:,4) - (current_point_a(1) * ones(length(det_gramian),1));
   %  valid_indices = find(B);
   % 
   %  if ~isempty(valid_indices)
   %      filtered_svd_gramian = min_svd_gramian(valid_indices) .* (-dy(valid_indices));
   %      filtered_points = all_next_points(valid_indices, :);
   %      [~, select_index] = min(filtered_svd_gramian);
   %      next_chosen_point = filtered_points(select_index, :);
   %      disp('unobs index chosen');
   %  else
   %      [~, select_index] = max(-log(real(det_gramian)) .* (dy));
   %      next_chosen_point = all_next_points(select_index, :);
   %      disp('max -log(det(W)) chosen');
   %  end
   %  disp("NExt chosen point");
   %  disp(next_chosen_point);

    % Select next point
    disp('Starting point selection...');
    
    % Check input variables
    if ~exist('min_svd_gramian', 'var') || isempty(min_svd_gramian)
        error('min_svd_gramian is undefined or empty');
    end
    if ~exist('meas_temp', 'var') || isempty(meas_temp) || size(meas_temp, 2) < 4
        error('meas_temp is undefined, empty, or has fewer than 4 columns');
    end
    if ~exist('det_gramian', 'var') || isempty(det_gramian)
        error('det_gramian is undefined or empty');
    end
    if ~exist('all_next_points', 'var') || isempty(all_next_points)
        error('all_next_points is undefined or empty');
    end
    if ~exist('last_time', 'var') || ~exist('last_point', 'var') || ...
       ~exist('theta_hat', 'var') || ~exist('k_hat', 'var') || ~exist('t0', 'var')
        error('One or more inputs to estimate_a are undefined');
    end
    
    % Compute B
    B = min_svd_gramian < 1/1e-15;
    disp('min_svd_gramian:'); disp(min_svd_gramian);
    disp('B:'); disp(B);
    
    % Compute current_point_a
    current_point_a = estimate_a(last_time, last_point, theta_hat, k_hat, t0);
    disp('current_point_a before rounding:'); disp(current_point_a);
    if isempty(current_point_a) || any(isnan(current_point_a)) || any(isinf(current_point_a))
        error('estimate_a returned invalid result');
    end
    current_point_a = round(current_point_a, 15);
    disp('current_point_a after rounding:'); disp(current_point_a);
    
    % Compute dy
    if length(meas_temp(:,4)) ~= length(det_gramian)
        error('Dimension mismatch: length(meas_temp(:,4)) = %d, length(det_gramian) = %d', ...
              length(meas_temp(:,4)), length(det_gramian));
    end
    dy = meas_temp(:,4) - (current_point_a(1) * ones(length(det_gramian),1));
    disp('dy:'); disp(dy);
    if any(isnan(dy)) || any(isinf(dy))
        error('dy contains NaN or Inf');
    end
    
    % Find valid indices
    valid_indices = find(B);
    disp('valid_indices:'); disp(valid_indices);
    
    if ~isempty(valid_indices)
        disp('Entering if branch');
        filtered_svd_gramian = min_svd_gramian(valid_indices) .* (-dy(valid_indices));
        disp('filtered_svd_gramian:'); disp(filtered_svd_gramian);
        if isempty(filtered_svd_gramian) || any(isnan(filtered_svd_gramian)) || any(isinf(filtered_svd_gramian))
            error('filtered_svd_gramian is empty or contains invalid values');
        end
        filtered_points = all_next_points(valid_indices, :);
        [~, select_index] = min(filtered_svd_gramian);
        disp('select_index (if):'); disp(select_index);
        if select_index > size(filtered_points, 1)
            error('select_index (%d) exceeds filtered_points rows (%d)', select_index, size(filtered_points, 1));
        end
        next_chosen_point = filtered_points(select_index, :);
        disp('unobs index chosen');
    else
        disp('Entering else branch');
        temp = -log(real(det_gramian)) .* (dy);
        disp('Objective function (-log(real(det_gramian)) .* dy):'); disp(temp);
        if any(isnan(temp)) || any(isinf(temp))
            error('Objective function contains NaN or Inf');
        end
        [~, select_index] = max(temp);
        disp('select_index (else):'); disp(select_index);
        if select_index > size(all_next_points, 1)
            error('select_index (%d) exceeds all_next_points rows (%d)', select_index, size(all_next_points, 1));
        end
        next_chosen_point = all_next_points(select_index, :);
        disp('max -log(det(W)) chosen');
    end
    
    disp('NExt chosen point');
    disp(next_chosen_point);

    % if ~isempty(valid_indices)
    %     filtered_svd_gramian = min_svd_gramian(valid_indices) .* (-dy(valid_indices));
    %     [~, select_index] = min(filtered_svd_gramian);
    %     next_chosen_point = all_next_points(valid_indices(select_index), :);
    %     disp('Next chosen point (min svd):');
    %     disp(next_chosen_point);
    % else
    %     [~, select_index] = max(-log(real(det_gramian)) .* dy);
    %     next_chosen_point = all_next_points(select_index, :);
    %     disp('Next chosen point (max -log(det)):');
    %     disp(next_chosen_point);
    % end
    % Convert next chosen point to geographic coordinates
    [next_lat, next_lon] = cartesian_to_latlon(next_chosen_point(1), next_chosen_point(2), lat0, lon0);
    disp(['Next chosen point (geographic): (lat: ', num2str(next_lat, '%.6f'), ', lon: ', num2str(next_lon, '%.6f'), ')']);
    % Save geographic coordinates to CSV
    save_geo_coordinates('next_points_geo.csv', next_lat, next_lon);
    % --- NEW: also append to all_waypoints.csv ---
    save_geo_coordinates(all_wp_file, next_lat, next_lon);
    
    % Wait for new measurement in initial_measurements.csv
    disp('Waiting for new measurement in initial_measurements.csv...');
    timeout = 3000;
    poll_interval = 1;
    start_time = tic;
    new_measurement_found = false;
    while ~new_measurement_found
        if toc(start_time) > timeout
            error('Timeout: No new measurement received within %d seconds', timeout);
        end
        try
            data = readmatrix('initial_measurements.csv');
            if size(data, 1) > last_row_count
                new_measurement_found = true;
                last_row_count = size(data, 1);
                disp('New measurement received.');
            end
        catch e
            disp(['Error reading CSV: ', e.message]);
        end
        pause(poll_interval);
    end
    
    % Process the new measurement
    latest_measurement = read_measurements('initial_measurements.csv', true);
    [x, y] = latlon_to_cartesian(latest_measurement(1), latest_measurement(2), lat0, lon0);
    t = latest_measurement(3);
    concentration = latest_measurement(4);
    cartesian_measurements = [cartesian_measurements; x, y, t, concentration];
    
    % Plot immediately after getting the first next chosen point
    if ~first_point_plotted
        plotLocations(cartesian_measurements(1:end-1,1:2), cartesian_measurements(end,1:2));
        disp('First next chosen point plotted. Press any key to continue...');
        pause;
        first_point_plotted = true;
    end
    
    % Update parameters
    [theta_hat, mu_hat, k_hat] = estimate_parameters(cartesian_measurements, [theta_hat; mu_hat; k_hat], t0, sigma_e);
    
    % Update A and Gramian
    a = estimate_a(t, next_chosen_point, theta_hat, k_hat, t0);
    A = [A; a];
    
    [sensor_plus_x, sensor_minus_x, sensor_plus_y, sensor_minus_y] = get_perturbed_readings(...
        next_chosen_point(1), next_chosen_point(2), epsilon, t, mu_hat, b, sigma_e, theta_hat, k_hat, t0);
    phi_epsilon = [sensor_plus_x - sensor_minus_x; sensor_plus_y - sensor_minus_y];
    last_gramian = calculate_single_step_gramian(phi_epsilon, epsilon);
    
    % Update criteria
    distance_travelled = distance_travelled + next_radius;
    del_criteria = norm(next_chosen_point - theta_hat);
    
    disp('Updated Parameters and Criteria:');
    disp(['theta_hat: ', mat2str(theta_hat)]);
    disp(['mu_hat: ', num2str(mu_hat)]);
    disp(['k_hat: ', num2str(k_hat)]);
    disp(['del_criteria: ', num2str(del_criteria)]);
end

% Write stop command to next_points_geo.csv
write_stop_command('next_points_geo.csv');
disp('Algorithm converged. Wrote stop command to next_points_geo.csv');

% Final results
total_time_taken = toc;
disp('Total system time for convergence:');
disp(total_time_taken);
disp('Distance travelled:');
disp(distance_travelled);
disp('Estimated source:');
disp(theta_hat);

% Save results
filename = 'ugv_results.csv';
method = 'EMGR';
source_estimation_error = NaN;
write_simulation_results_to_csv(filename, method, random_seed, total_time_taken, distance_travelled, source_estimation_error);
