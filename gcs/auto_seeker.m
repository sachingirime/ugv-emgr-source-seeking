% auto_seeker.m

% Raspberry Pi TCP setup
raspi_ip   = 'xxx.xxx.xxx.xxx';  % set to your Raspberry Pi's IP on the shared WiFi
raspi_port = 65432;          % your Pi's port
tcp_client = tcpclient(raspi_ip, raspi_port);
tcp_client.Timeout = 60;     % Increase timeout to 30 seconds (adjust as needed)
disp('Connected to RPi.');


% Startup circle parameters
p_init  = 10;               % number of startup points
R       = 5;                % circle radius (m)
R_earth = 6371000;          % Earth radius (m)

% Precompute circle offsets in meters relative to origin
startupOffsets = zeros(p_init,2);
for idx = 1:p_init
    theta  = 2*pi*(idx-1)/p_init;
    dNorth = R * cos(theta);
    dEast  = R * sin(theta);
    startupOffsets(idx,:) = [dNorth, dEast];
end

% Data storage
dataset     = zeros(0,4);   % [lat,lon,time,ppm]
originLat   = NaN;
originLon   = NaN;
circleCount = 0;
originTime  = NaN;
emgr_phase  = false;        % Flag to track if we're in EMGR phase

% Main acquisition loop
while true
    % 1) Read JSON
    try
        raw = readline(tcp_client);
        disp(['Received JSON: ', raw]);
    catch e
        disp(['Error reading JSON: ', e.message]);
        pause(0.1); continue;
    end
    if isempty(raw)
        disp('Empty JSON received, retrying...');
        pause(0.1); continue;
    end
    try
        pkt = jsondecode(raw);
        disp(['Parsed JSON: ', jsonencode(pkt)]);
    catch e
        disp(['Error parsing JSON: ', e.message]);
        pause(0.1); continue;
    end

    % 2) Skip arrival-only messages during initial circle
    if isfield(pkt,'arrived') && pkt.arrived && circleCount <= p_init
        disp('Arrival confirmation received during initial circle, waiting for next data...');
        continue;
    end

    % 3) Valid GPS?
    if ~isfield(pkt,'latitude') || isempty(pkt.latitude)
        disp('Invalid or missing GPS data, skipping...');
        continue;
    end

    % 4) Timestamp (POSIX)
    try
        ts = posixtime(datetime(pkt.timestamp, ...
            'InputFormat','yyyy-MM-dd''T''HH:mm:ss.SSSSSSZ', ...
            'TimeZone','UTC'));
        disp(['Timestamp: ', num2str(ts)]);
    catch e
        disp(['Error parsing timestamp: ', e.message]);
        continue;
    end

    % Initialize originTime on first valid sample
    if isnan(originTime)
        originTime = ts;
        rel_time = 0;
        disp('Origin time set to first measurement.');
    else
        rel_time = ts - originTime;  % seconds since start
        disp(['Relative time: ', num2str(rel_time), ' seconds']);
    end

    % 5) Record measurement with relative time
    dataset(end+1,:) = [pkt.latitude, pkt.longitude, rel_time, pkt.methane_ppm];
    disp(['New measurement recorded: Lat=', num2str(pkt.latitude), ...
          ', Lon=', num2str(pkt.longitude), ...
          ', RelTime=', num2str(rel_time), ...
          ', Methane=', num2str(pkt.methane_ppm)]);

    N = size(dataset,1);
    if N==1
        % Record true start for closing the loop
        startLat = pkt.latitude;
        startLon = pkt.longitude;
        % Place start at top: shift origin one radius south
        shiftLat = (R/R_earth)*(180/pi);
        originLat = pkt.latitude - shiftLat;
        originLon = pkt.longitude;
        disp(['Origin set: Lat=', num2str(originLat), ', Lon=', num2str(originLon)]);
        % Skip the first waypoint (rover's current position)
        circleCount = 1;
        disp('Starting initial circle navigation.');
    end

    % 6) Compute next waypoint
    if circleCount < p_init
        % Incremental perimeter waypoint
        circleCount = circleCount + 1;
        dNorth = startupOffsets(circleCount,1);
        dEast  = startupOffsets(circleCount,2);
        nextLat = originLat + (dNorth / R_earth) * (180/pi);
        nextLon = originLon + (dEast  / (R_earth * cosd(originLat))) * (180/pi);
        disp(['Circle waypoint ', num2str(circleCount), ': Lat=', num2str(nextLat), ...
              ', Lon=', num2str(nextLon)]);
        
        % Send waypoint and wait for arrival
        % --- after sending the first EMGR waypoint ---
        writeline(tcp_client, jsonencode(struct('latitude', nextLat, 'longitude', nextLon)));
        disp(['Sent first EMGR waypoint: Lat=', num2str(nextLat), ', Lon=', num2str(nextLon)]);
        
        % Immediately wait here so the top-of-loop reader doesn't steal the arrival
        while true
            raw2 = readline(tcp_client);
            if isempty(raw2), pause(0.1); continue; end
            try
                m2 = jsondecode(raw2);
                if isfield(m2,'arrived') && m2.arrived
                    disp('Rover arrived at first EMGR waypoint.');
                    break;
                end
            catch
                % ignore malformed/non-arrival lines
            end
            pause(0.1);
        end

% (Then proceed to update dataset / ask nextwaypoint.m for the next point)
        
    elseif circleCount == p_init
        % After full circle, return to starting point
        circleCount = circleCount + 1;
        nextLat = startLat;
        nextLon = startLon;
        disp('Returning to starting point to complete initial circle.');
        
        % Send waypoint and wait for arrival
        writeline(tcp_client, jsonencode(struct('latitude', nextLat, 'longitude', nextLon)));
        disp(['Sent waypoint: Lat=', num2str(nextLat), ', Lon=', num2str(nextLon)]);
        
        % Wait for arrival
        while true
            raw2 = readline(tcp_client);
            if isempty(raw2)
                disp('Empty response, waiting for arrival...');
                pause(0.1); continue;
            end
            try
                m2 = jsondecode(raw2);
                if isfield(m2,'arrived') && m2.arrived
                    disp('Rover arrived at starting point.');
                    break;
                end
            catch e
                disp(['Error parsing arrival: ', e.message]);
            end
            pause(0.1);
        end
        
        % Dump dataset to initial_measurements.csv
        disp('Initial circle completed, saving dataset to initial_measurements.csv...');
        writematrix(dataset, 'initial_measurements.csv');
        disp('Dataset saved to initial_measurements.csv');
        
        % Clear next_points_geo.csv if it exists
        if isfile('next_points_geo.csv')
            delete('next_points_geo.csv');
            disp('Cleared existing next_points_geo.csv');
        end
        
        % Start nextwaypoint.m ONLY ONCE
        disp('Starting nextwaypoint.m for EMGR navigation...');
        if ispc  % Windows
            system('start "" matlab -minimize -r "try, nextwaypoint, catch ME, disp(getReport(ME)), end;"');
        elseif isunix  % Linux/Mac
            system('nohup matlab -nodesktop -nosplash -r "try, nextwaypoint, catch ME, disp(getReport(ME)), end;" > nextwaypoint_log.txt 2>&1 &');
        else
            error('Unsupported OS');
        end
        disp('nextwaypoint.m started. Now entering EMGR phase.');
        
        % Set flag to enter EMGR phase
        emgr_phase = true;
        
        % Wait for first waypoint from nextwaypoint.m
        disp('Waiting for first waypoint from nextwaypoint.m...');
        timeout = 300;
        start_time = tic;
        while ~isfile('next_points_geo.csv')
            if toc(start_time) > timeout
                error('Timeout waiting for next_points_geo.csv');
            end
            disp('Waiting for next_points_geo.csv to be created...');
            pause(1);
        end
        
        % Read the first waypoint
        try
            next_data = readmatrix('next_points_geo.csv');
            if size(next_data, 2) >= 2
                nextLat = next_data(1,1);
                nextLon = next_data(1,2);
                disp(['First waypoint from next_points_geo.csv: Lat=', num2str(nextLat), ...
                      ', Lon=', num2str(nextLon)]);
            else
                error('Invalid format in next_points_geo.csv');
            end
        catch e
            disp(['Error reading next_points_geo.csv: ', e.message]);
            pause(1); continue;
        end
        
        % Clear next_points_geo.csv for next iteration
        fid = fopen('next_points_geo.csv', 'w');
        fclose(fid);
        disp('Cleared next_points_geo.csv for next waypoint.');
        
        % Send rover to first EMGR waypoint
        writeline(tcp_client, jsonencode(struct('latitude', nextLat, 'longitude', nextLon)));
        disp(['Sent first EMGR waypoint: Lat=', num2str(nextLat), ', Lon=', num2str(nextLon)]);
        
    elseif emgr_phase
    % ================= EMGR phase =================
    % Pattern: (SEND current queued WP) -> (WAIT for arrival) -> (SAVE) -> (QUEUE next WP) -> (continue)
    % This guarantees no generic 'readline' happens between a send and its arrival wait.

    % -- 1) Send the currently queued EMGR waypoint (if any) and wait for arrival
    if exist('nextLat','var') && exist('nextLon','var') && isfinite(nextLat) && isfinite(nextLon)
        writeline(tcp_client, jsonencode(struct('latitude', nextLat, 'longitude', nextLon)));
        disp(sprintf('Sent EMGR waypoint: Lat=%.8f, Lon=%.8f', nextLat, nextLon));
    else
        disp('EMGR: No queued waypoint yet (first entry or waiting on next_points). Skipping send this cycle.');
    end

    % Wait for arrival confirmation (paired with the send above)
    disp('EMGR phase: Waiting for rover arrival...');
    while true
        raw_arrival = readline(tcp_client);
        if isempty(raw_arrival)
            pause(0.1); continue;
        end
        try
            arrival_msg = jsondecode(raw_arrival);
            if isfield(arrival_msg,'arrived') && arrival_msg.arrived
                disp('Rover arrived at EMGR waypoint.');
                break;
            end
        catch e
            % Ignore non-JSON/telemetry lines; keep waiting
            disp(['Error parsing arrival (ignored): ', e.message]);
        end
        pause(0.1);
    end

    % -- 2) Persist latest dataset snapshot (dataset is filled by your generic telemetry reads)
    writematrix(dataset, 'initial_measurements.csv');
    disp('Updated initial_measurements.csv with latest measurement.');

    % -- 3) Wait for nextwaypoint.m to produce the NEXT waypoint (or "stop")
    disp('Waiting for nextwaypoint.m to generate next waypoint...');
    timeout = 300; t0 = tic; raw_np = '';
    while true
        if isfile('next_points_geo.csv')
            try
                raw_np = strtrim(fileread('next_points_geo.csv'));  % safe even if the file contains "stop"
            catch
                raw_np = '';
            end
            if ~isempty(raw_np)
                break;
            end
        end
        if toc(t0) > timeout
            error('Timeout waiting for next waypoint');
        end
        pause(0.5);
    end

    % -- 4) Interpret content: "stop" or numeric waypoint
    if startsWith(lower(raw_np), "stop")
        % Optionally tell the rover to halt
        try, writeline(tcp_client, jsonencode(struct('command','stop'))); end
        disp('Stop command received, terminating navigation.');
        break;  % exit main loop
    else
        % Parse numeric waypoint(s)
        try
            M = readmatrix('next_points_geo.csv');
        catch e
            error('Failed to parse next_points_geo.csv as numeric: %s', e.message);
        end
        if isempty(M) || size(M,2) < 2 || any(~isfinite(M(1,1:2)))
            error('Invalid format in next_points_geo.csv (expected 2 numeric columns or "stop").');
        end
        % Queue for NEXT iteration’s send
        nextLat = M(1,1);
        nextLon = M(1,2);
        disp(sprintf('Queued next EMGR waypoint: Lat=%.8f, Lon=%.8f', nextLat, nextLon));
    end

    % -- 5) Clear file for the next iteration
    fid = fopen('next_points_geo.csv', 'w'); fclose(fid);
    disp('Cleared next_points_geo.csv for next waypoint.');

    % CRITICAL: Do NOT send here. The send must be paired with an immediate wait,
    % which happens at the very start of this EMGR block on the next loop.
    continue;

% Update dataset with current measurement and save to CSV
writematrix(dataset, 'initial_measurements.csv');
disp('Updated initial_measurements.csv with latest measurement.');

% --- TEXT-FIRST WAIT FOR NEXT WAYPOINT (handles "stop" cleanly) ---
disp('Waiting for nextwaypoint.m to generate next waypoint...');
timeout = 300; t0 = tic; raw_np = '';
while true
    if isfile('next_points_geo.csv')
        try
            raw_np = strtrim(fileread('next_points_geo.csv'));  % safe if file contains "stop"
        catch
            raw_np = '';
        end
        if ~isempty(raw_np)
            break;  % we have content to interpret
        end
    end
    if toc(t0) > timeout
        error('Timeout waiting for next waypoint');
    end
    pause(0.5);
end

% --- Interpret content: stop vs numeric waypoint ---
if startsWith(lower(raw_np), "stop")
    % optional: tell rover listener to halt immediately, if supported
    try, writeline(tcp_client, jsonencode(struct('command','stop'))); end
    disp('Stop command received, terminating navigation.');
    break;
else
    % parse numeric waypoint(s)
    try
        M = readmatrix('next_points_geo.csv');
    catch e
        error('Failed to parse next_points_geo.csv as numeric: %s', e.message);
    end

    if ~isempty(M) && size(M,2) >= 2 && all(isfinite(M(1,1:2)))
        nextLat = M(1,1);
        nextLon = M(1,2);
        disp(['Next waypoint: Lat=', num2str(nextLat), ', Lon=', num2str(nextLon)]);
    else
        error('Invalid format in next_points_geo.csv (expected 2 numeric columns or "stop").');
    end
end
    end

end

disp('Navigation completed.');
