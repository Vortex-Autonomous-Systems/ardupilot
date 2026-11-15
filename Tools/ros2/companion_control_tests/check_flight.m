function [ok, checks] = check_flight(csv_path, limits)
% CHECK_FLIGHT  Check a recorded flight against its flight envelope.
%
%   [ok, checks] = check_flight(csv_path) reads the flight.csv written by
%   run.py and checks what the vehicle did, as seen by the ground station,
%   independently of the scenario checks made while it flew:
%
%     - the telemetry never stopped, whatever was done to the companion link
%     - tilt, speed and vertical speed stayed inside the envelope
%     - an aircraft never came back to the ground in the middle of the flight
%     - the flight ended on the ground and disarmed
%
%   checks is a table with one row per check, ok is true if all passed.
%   limits is an optional struct overriding the defaults for the vehicle,
%   which is taken from the name of the directory the file is in.
%
%   Only base MATLAB is needed.

    [~, name] = fileparts(fileparts(csv_path));
    if nargin < 2
        limits = struct();
    end
    limits = with_defaults(limits, name);

    opts = detectImportOptions(csv_path, 'TextType', 'string');
    opts = setvartype(opts, 'scenario', 'string');
    data = readtable(csv_path, opts);
    data = data(~isnan(data.roll) & ~isnan(data.mode), :);
    t = data.t - data.t(1);
    height = -data.down;
    speed = sqrt(data.vn.^2 + data.ve.^2);
    tilt = acosd(cos(data.roll) .* cos(data.pitch));
    armed = data.armed == 1;

    names = strings(0, 1);
    passed = false(0, 1);
    detail = strings(0, 1);
    function add(check_name, check_passed, check_detail)
        names(end + 1, 1) = check_name;
        passed(end + 1, 1) = check_passed;
        detail(end + 1, 1) = check_detail;
    end

    % ---- the record itself ------------------------------------------------
    add("flight was recorded", height(end) > -Inf && numel(t) > 100 && any(armed), ...
        sprintf("%d samples over %.0f s, armed for %.0f s", numel(t), t(end), sum(diff(t) .* armed(1:end-1))));

    gaps = diff(t);
    [worst_gap, at] = max(gaps);
    add("telemetry never stopped", worst_gap < limits.max_gap_s, ...
        sprintf("longest gap %.2f s at t=%.0f s (%s), limit %.1f s", worst_gap, t(at), data.scenario(at), limits.max_gap_s));

    % ---- the envelope while armed -----------------------------------------
    [worst_tilt, at] = max(tilt .* armed);
    add("tilt inside the envelope", worst_tilt < limits.max_tilt_deg, ...
        sprintf("%.1f deg at t=%.0f s (%s), limit %.0f deg", worst_tilt, t(at), data.scenario(at), limits.max_tilt_deg));

    [worst_speed, at] = max(speed .* armed);
    add("ground speed inside the envelope", worst_speed < limits.max_speed_ms, ...
        sprintf("%.1f m/s at t=%.0f s (%s), limit %.0f m/s", worst_speed, t(at), data.scenario(at), limits.max_speed_ms));

    [worst_vertical, at] = max(abs(data.vd) .* armed);
    add("vertical speed inside the envelope", worst_vertical < limits.max_vertical_ms, ...
        sprintf("%.1f m/s at t=%.0f s (%s), limit %.0f m/s", worst_vertical, t(at), data.scenario(at), limits.max_vertical_ms));

    add("height inside the envelope", max(height) < limits.max_height_m, ...
        sprintf("highest %.1f m, limit %.0f m", max(height), limits.max_height_m));

    % ---- an aircraft stays in the air until its last scenario ---------------
    if limits.flies
        airborne = find(armed & height > limits.airborne_m, 1);
        last_scenario = data.scenario(end);
        in_flight = false(size(t));
        if ~isempty(airborne)
            in_flight(airborne:end) = armed(airborne:end) & data.scenario(airborne:end) ~= last_scenario;
        end
        if any(in_flight)
            [lowest, at] = min(height + ~in_flight * 1e6);
            add("never back on the ground in mid flight", lowest > limits.floor_m, ...
                sprintf("lowest %.1f m at t=%.0f s (%s), floor %.1f m", lowest, t(at), data.scenario(at), limits.floor_m));
        else
            add("never back on the ground in mid flight", false, "the aircraft never got airborne");
        end
        add("ended on the ground", height(end) < limits.airborne_m, sprintf("final height %.1f m", height(end)));
        add("ended disarmed", ~armed(end), sprintf("armed = %d in the last sample", armed(end)));
    end

    checks = table(names, passed, detail, 'VariableNames', {'check', 'passed', 'detail'});
    ok = all(passed);
end

function limits = with_defaults(limits, name)
% envelope by vehicle type, from the name of the flight
    if contains(name, "rover")
        defaults = struct('flies', false, 'max_tilt_deg', 20, 'max_speed_ms', 12, 'max_vertical_ms', 2, ...
            'max_height_m', 5);
    elseif contains(name, "quadplane")
        % in forward flight the simulated aircraft circles at 50 to 55 degrees of bank and
        % overshoots to about 80 for a moment when RTL reverses the turn
        defaults = struct('flies', true, 'max_tilt_deg', 85, 'max_speed_ms', 40, 'max_vertical_ms', 12, ...
            'max_height_m', 150);
    else
        defaults = struct('flies', true, 'max_tilt_deg', 45, 'max_speed_ms', 15, 'max_vertical_ms', 8, ...
            'max_height_m', 60);
    end
    defaults.max_gap_s = 1.5;
    defaults.airborne_m = 2.0;
    defaults.floor_m = 1.0;
    fields = fieldnames(defaults);
    for i = 1:numel(fields)
        if ~isfield(limits, fields{i})
            limits.(fields{i}) = defaults.(fields{i});
        end
    end
end
