function ok = check_all_flights(results_dir, out_dir)
% CHECK_ALL_FLIGHTS  Plot and check every flight under a results directory.
%
%   ok = check_all_flights(results_dir, out_dir) runs plot_flight and
%   check_flight on each <results_dir>/<flight>/flight.csv, writes the
%   figures, a summary per flight and matlab_checks.csv into out_dir, and
%   returns true if every check of every flight passed.
%
%   From a shell:
%     matlab -batch "addpath('<this directory>'); exit(~check_all_flights('<results>', '<out>'))"

    if nargin < 2
        out_dir = fullfile(results_dir, 'matlab');
    end
    if ~exist(out_dir, 'dir')
        mkdir(out_dir);
    end

    entries = dir(results_dir);
    all_checks = table();
    ok = true;
    flights = 0;
    for i = 1:numel(entries)
        csv_path = fullfile(results_dir, entries(i).name, 'flight.csv');
        if ~entries(i).isdir || ~isfile(csv_path)
            continue
        end
        flights = flights + 1;
        plot_flight(csv_path, out_dir);
        [flight_ok, checks] = check_flight(csv_path);
        checks = addvars(checks, repmat(string(entries(i).name), height(checks), 1), 'Before', 1, ...
            'NewVariableNames', 'flight');
        all_checks = [all_checks; checks]; %#ok<AGROW>
        ok = ok && flight_ok;
        fprintf('%-18s %s\n', entries(i).name, mat2str(flight_ok));
    end

    if flights == 0
        error('no flight.csv found under %s', results_dir);
    end
    writetable(all_checks, fullfile(out_dir, 'matlab_checks.csv'));
    disp(all_checks(:, {'flight', 'check', 'passed', 'detail'}));
    fprintf('%d flights, %d checks, %d failed\n', flights, height(all_checks), sum(~all_checks.passed));
end
