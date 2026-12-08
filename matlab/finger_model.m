%% finger_model.m - Estimate the finger model from recorded tests and compare
%                   the model response with the real data
%
% MODEL 
%   One degree of freedom per finger, q = MCP angle:
%       mcp = (s - s0) / r_eff        pip = k1 * mcp        dip = k2 * pip
%   s     slide position read by the VL6180X on the ESP32 (mm)
%   s0    slide position where the finger is straight (mm)
%   r_eff effective moment arm of the cable (mm per rad)
%   k1,k2 coupling between joints
%   The four parameters are unknown: this script estimates them from each
%   test. The cable is taken as rigid, so stretch and backlash show up as a
%   loop in the measured points.
%
% DATA: one file per rosbag, tests/test_<number>.csv, plain text
%   Line 1   phalanx lengths in mm: proximal, middle, distal. Either 3
%            numbers (used for every finger) or 12 numbers (index, middle,
%            ring, pinky).
%   Line 2   column names. Needed: t, finger, s, mcp, pip, dip. Other
%            columns (current, speed, ...) may be there and are ignored.
%   Line 3+  one sample per row, numbers separated by commas:
%              t       time of the sample (s), the same clock for all rows
%              finger  1 = index, 2 = middle, 3 = ring, 4 = pinky
%              s       slide position (mm)             from the ESP32
%              mcp, pip, dip   flexion angles (deg)    from CapturyLive
%            A row holds what that sample has and NaN for the rest: an
%            ESP32 row has s and NaN angles, a Captury row has angles and
%            NaN in s. The script pairs them in time. Rows that already
%            have everything are used as they are.
%   Example:
%       45.0,25.0,20.0
%       t,finger,s,mcp,pip,dip
%       1796614083.7900,1,NaN,5.2,6.1,3.9
%       1796614083.8120,1,12.4,NaN,NaN,NaN
%   tests/test_0.csv is a synthetic example to try the script. Its index
%   finger was made with k1 = 1.10, k2 = 0.70, r_eff = 20 mm/rad, s0 = 10 mm.
%
% No ROS is needed here. The estimated model is printed in the form the
% ESP32 will compute.

clearvars; close all; clc;

%% 1. SETTINGS  <-- edit here
tests       = 0;             % test numbers to analyse, for example [1 2 3]
finger      = "index";       % index | middle | ring | pinky
dataFolder  = fullfile(fileparts(mfilename("fullpath")), "tests");
saveFigures = false;         % true: save each figure as PNG next to the data

lim.minAngleRange = 15;      % deg the finger must move to estimate k1, k2, r_eff
lim.minSlideRange = 5;       % mm the slide must move to estimate r_eff
lim.maxTimeGap    = 0.10;    % s: a slide sample farther than this from a
                             %    Captury sample is not used

%% 2. ESTIMATE AND COMPARE, TEST BY TEST
finger = lower(string(finger));
fingerNames = ["index" "middle" "ring" "pinky"];
assert(ismember(finger, fingerNames), "finger must be index, middle, ring or pinky");
fingerNumber = find(fingerNames == finger);

results = table();
for n = tests(:)'
    file = fullfile(dataFolder, sprintf("test_%d.csv", n));
    T = readTest(file, fingerNumber);          % tables of this finger
    [P, S] = estimateModel(T, lim);            % parameters, paired samples
    rmsDeg = rmsError(S.th, fingerModel(S.s, P));

    printTest(n, finger, T, S, P, rmsDeg);
    fig = plotTest(n, finger, T, S, P);
    if saveFigures
        exportgraphics(fig, fullfile(dataFolder, sprintf("test_%d_%s.png", n, finger)), ...
            "Resolution", 200);
    end

    results = [results; table(n, P.k1, P.k2, P.rEff, P.s0, rmsDeg(1), rmsDeg(2), rmsDeg(3), ...
        'VariableNames', {'test', 'k1', 'k2', 'r_eff_mm', 's0_mm', ...
        'rms_mcp_deg', 'rms_pip_deg', 'rms_dip_deg'})]; %#ok<AGROW>
end

%% 3. SUMMARY OF ALL THE TESTS
fprintf("\n%s finger, all tests:\n", finger);
disp(results);
if height(results) > 1
    v = results{:, 2:5};
    fprintf("mean   k1 %.3f   k2 %.3f   r_eff %.2f mm/rad   s0 %.2f mm\n", mean(v, 1, "omitnan"));
    fprintf("std    k1 %.3f   k2 %.3f   r_eff %.2f mm/rad   s0 %.2f mm\n", std(v, 0, 1, "omitnan"));
end

%% ------------------------------------------------------------------------
%  LOCAL FUNCTIONS
%  ------------------------------------------------------------------------

function th = fingerModel(s, P)
%FINGERMODEL Joint angles [mcp pip dip] (deg) for slide positions s (mm).
    mcp = rad2deg((s(:) - P.s0) / P.rEff);
    th = [mcp, P.k1 * mcp, P.k1 * P.k2 * mcp];
end

function T = readTest(file, fingerNumber)
%READTEST Tables of one finger from a test file (format in the header).
%   T.L   phalanx lengths (mm)
%   T.tA  time (s) and T.ang = [mcp pip dip] (deg) of the Captury samples
%   T.tS  time (s) and T.s (mm) of the slide samples
    assert(isfile(file), "Test file not found: %s", file);
    fid = fopen(file, "r");
    closeFile = onCleanup(@() fclose(fid));
    lengths = str2double(strsplit(strtrim(fgetl(fid)), ','));
    names = lower(strtrim(string(strsplit(strtrim(fgetl(fid)), ','))));
    C = textscan(fid, repmat('%f', 1, numel(names)), 'Delimiter', ',', ...
        'CollectOutput', true, 'EmptyValue', NaN);
    data = C{1};
    if ~feof(fid)
        warning("%s: stopped reading after %d rows, the next row has a field " + ...
            "that is not a number.", file, size(data, 1));
    end

    assert(all(isfinite(lengths)) && ismember(numel(lengths), [3 12]), ...
        "%s: line 1 must have 3 or 12 phalanx lengths (mm).", file);
    if numel(lengths) == 12
        lengths = lengths(3 * (fingerNumber - 1) + (1:3));
    end
    T.L = lengths;

    needed = ["t" "finger" "s" "mcp" "pip" "dip"];
    missing = needed(~ismember(needed, names));
    assert(isempty(missing), "%s: line 2 has no column named %s.", file, strjoin(missing, ", "));
    assert(numel(unique(names)) == numel(names), "%s: a column name is repeated.", file);
    column = @(M, name) M(:, names == name);

    D = data(column(data, "finger") == fingerNumber, :);
    t = column(D, "t");
    hasS = isfinite(t) & isfinite(column(D, "s"));
    hasA = isfinite(t) & isfinite(column(D, "mcp"));

    [T.tS, iu] = unique(t(hasS));               % sorted, no repeated instants
    s = column(D(hasS, :), "s");
    T.s = s(iu);
    [T.tA, iu] = unique(t(hasA));
    A = [column(D(hasA, :), "mcp"), column(D(hasA, :), "pip"), column(D(hasA, :), "dip")];
    T.ang = A(iu, :);
end

function [P, S] = estimateModel(T, lim)
%ESTIMATEMODEL k1, k2, r_eff and s0 of one test; NaN = could not be estimated.
    P = struct("L", T.L, "k1", NaN, "k2", NaN, "rEff", NaN, "s0", NaN);

    % Coupling, from every Captury sample: pip = k1 * mcp, dip = k2 * pip
    P.fit1 = coupling(T.ang(:, 1), T.ang(:, 2), lim.minAngleRange);
    P.fit2 = coupling(T.ang(:, 2), T.ang(:, 3), lim.minAngleRange);
    P.k1 = P.fit1.k;
    P.k2 = P.fit2.k;

    % Slide: Captury angles at the instants the ESP32 read the distance,
    % then the straight line mcp (deg) = c(1) * s + c(2)
    S = pairSamples(T, lim.maxTimeGap);
    if numel(S.s) >= 10 && max(S.s) - min(S.s) >= lim.minSlideRange ...
            && max(S.th(:, 1)) - min(S.th(:, 1)) >= lim.minAngleRange
        c = polyfit(S.s, S.th(:, 1), 1);
        P.rEff = 1 / deg2rad(c(1));
        P.s0 = -c(2) / c(1);
    end
end

function S = pairSamples(T, maxGap)
%PAIRSAMPLES Captury angles interpolated at the slide instants.
%   S.t (s), S.s (mm), S.th = [mcp pip dip] (deg), one row per slide sample
%   that has a Captury sample closer than maxGap.
    S = struct("t", zeros(0, 1), "s", zeros(0, 1), "th", zeros(0, 3));
    if numel(T.tS) < 2 || numel(T.tA) < 2
        return
    end
    th = interp1(T.tA, T.ang, T.tS, "linear", NaN);
    gap = abs(interp1(T.tA, T.tA, T.tS, "nearest", NaN) - T.tS);
    ok = gap <= maxGap & all(isfinite(th), 2);
    S.t = T.tS(ok);  S.s = T.s(ok);  S.th = th(ok, :);
end

function fit = coupling(x, y, minRange)
%COUPLING Fit y = k*x through the origin; also a free line as a check.
    ok = isfinite(x) & isfinite(y);
    x = x(ok);  y = y(ok);
    fit = struct("k", NaN, "R2", NaN, "slope", NaN, "offset", NaN, "n", numel(x));
    if numel(x) < 10 || max(x) - min(x) < minRange
        return
    end
    fit.k = (x' * y) / (x' * x);
    fit.R2 = 1 - sum((y - fit.k * x).^2) / sum((y - mean(y)).^2);
    c = polyfit(x, y, 1);
    fit.slope = c(1);  fit.offset = c(2);
end

function e = rmsError(measured, model)
%RMSERROR RMS difference per joint (deg); NaN if there is nothing to compare.
    e = nan(1, 3);
    if ~isempty(measured)
        e = sqrt(mean((model - measured).^2, 1, "omitnan"));
    end
end

function printTest(n, finger, T, S, P, rmsDeg)
    fprintf("\nTest %d, %s finger\n", n, finger);
    fprintf("  phalanx lengths   %.1f  %.1f  %.1f mm\n", P.L);
    fprintf("  samples           %d Captury, %d slide, %d paired\n", ...
        numel(T.tA), numel(T.tS), numel(S.s));
    printFit("k1 = pip/mcp", P.fit1);
    printFit("k2 = dip/pip", P.fit2);
    if isfinite(P.rEff)
        fprintf("  r_eff             %.2f mm/rad\n", P.rEff);
        fprintf("  s0                %.2f mm\n", P.s0);
    else
        fprintf("  r_eff, s0         NOT estimated: too few paired samples, or the " + ...
            "slide or the finger moved too little\n");
    end
    fprintf("  RMS error (deg)   MCP %.1f   PIP %.1f   DIP %.1f\n", rmsDeg);
    if isfinite(P.rEff) && isfinite(P.k1) && isfinite(P.k2)
        fprintf("  For the ESP32 (deg, s in mm):\n");
        fprintf("      mcp = %.4f * (s - %.2f);   pip = %.3f * mcp;   dip = %.3f * pip;\n", ...
            rad2deg(1 / P.rEff), P.s0, P.k1, P.k2);
    end
end

function printFit(name, fit)
    if isfinite(fit.k)
        fprintf("  %-17s %.3f   (R2 %.3f; free line: slope %.3f, offset %+.1f deg)\n", ...
            name, fit.k, fit.R2, fit.slope, fit.offset);
    else
        fprintf("  %-17s NOT estimated: the joint moved too little (%d samples)\n", name, fit.n);
    end
end

function fig = plotTest(n, finger, T, S, P)
%PLOTTEST One figure per test: model response against the real data.
    col = lines(3);
    joint = ["MCP" "PIP" "DIP"];
    thModel = fingerModel(S.s, P);
    t0 = min([T.tA; T.tS]);
    if isempty(S.s)
        sGrid = zeros(0, 1);
    else
        sGrid = linspace(min(S.s), max(S.s), 100)';
    end
    thGrid = fingerModel(sGrid, P);

    fig = figure("Name", sprintf("Test %d - %s", n, finger), "Position", [60 60 1500 800]);
    tl = tiledlayout(fig, 2, 3, "TileSpacing", "compact", "Padding", "compact");
    title(tl, sprintf("Test %d, %s finger: model against real data", n, finger));

    % Joint angles against slide position
    nexttile(tl);  hold on;  grid on;
    for j = 1:3
        plot(S.s, S.th(:, j), ".", "Color", col(j, :), "MarkerSize", 8, ...
            "DisplayName", joint(j) + " real");
        plot(sGrid, thGrid(:, j), "-", "Color", col(j, :), "LineWidth", 1.8, ...
            "DisplayName", joint(j) + " model");
    end
    xlabel("Slide position s (mm)");  ylabel("Flexion angle (deg)");
    title("Joint angles vs slide");  legend("Location", "best");

    % Joint angles in time: real data and the model driven by the real slide
    nexttile(tl);  hold on;  grid on;
    for j = 1:3
        plot(T.tA - t0, T.ang(:, j), "-", "Color", col(j, :), "LineWidth", 1.2, ...
            "DisplayName", joint(j) + " real");
        plot(S.t - t0, thModel(:, j), "--", "Color", col(j, :), "LineWidth", 1.8, ...
            "DisplayName", joint(j) + " model");
    end
    xlabel("Time (s)");  ylabel("Flexion angle (deg)");
    title("Response in time");  legend("Location", "best");

    % Error in time
    nexttile(tl);  hold on;  grid on;
    for j = 1:3
        plot(S.t - t0, thModel(:, j) - S.th(:, j), "-", "Color", col(j, :), ...
            "DisplayName", joint(j));
    end
    yline(0, "k", "HandleVisibility", "off");
    xlabel("Time (s)");  ylabel("Model - real (deg)");
    title("Error");  legend("Location", "best");

    % Coupling between joints
    nexttile(tl);
    plotCoupling(T.ang(:, 1), T.ang(:, 2), P.fit1, "MCP (deg)", "PIP (deg)", "k1");
    nexttile(tl);
    plotCoupling(T.ang(:, 2), T.ang(:, 3), P.fit2, "PIP (deg)", "DIP (deg)", "k2");

    % Finger pose given by the model along the slide travel
    nexttile(tl);  hold on;  grid on;  axis equal;
    plot([-30 0], [0 0], "-", "Color", [0.6 0.6 0.6], "LineWidth", 4, "HandleVisibility", "off");
    if ~isempty(sGrid) && all(isfinite(thGrid(:)))
        nPose = 6;
        shade = flipud(gray(nPose + 2));
        pick = round(linspace(1, numel(sGrid), nPose));
        for i = 1:nPose
            pts = fingerPoints(thGrid(pick(i), :), P.L);
            plot(pts(:, 1), pts(:, 2), "-o", "Color", shade(i + 2, :), "LineWidth", 2, ...
                "MarkerFaceColor", shade(i + 2, :), ...
                "DisplayName", sprintf("s = %.0f mm", sGrid(pick(i))));
        end
        tip = zeros(numel(sGrid), 2);
        for i = 1:numel(sGrid)
            pts = fingerPoints(thGrid(i, :), P.L);
            tip(i, :) = pts(end, :);
        end
        plot(tip(:, 1), tip(:, 2), "r:", "LineWidth", 1.5, "DisplayName", "fingertip path");
        legend("Location", "best");
    end
    xlabel("x (mm), along the metacarpal");  ylabel("y (mm), flexion is down");
    title("Finger pose from the model (MCP at the origin)");
end

function plotCoupling(x, y, fit, xName, yName, kName)
    hold on;  grid on;
    plot(x, y, ".", "Color", [0.5 0.5 0.5], "DisplayName", "real");
    if isfinite(fit.k)
        xl = [0, max(x(isfinite(x)))];
        plot(xl, fit.k * xl, "-r", "LineWidth", 1.8, ...
            "DisplayName", sprintf("%s = %.3f", kName, fit.k));
        title(sprintf("%s = %.3f  (R^2 = %.3f)", kName, fit.k, fit.R2));
    else
        title(kName + " not estimated");
    end
    xlabel(xName);  ylabel(yName);  legend("Location", "best");
end

function pts = fingerPoints(th, L)
%FINGERPOINTS Planar positions (mm) of MCP, PIP, DIP and tip; MCP at the origin.
    phi = cumsum(deg2rad(th(:)));
    pts = [0 0; cumsum([L(:) .* cos(phi), -L(:) .* sin(phi)], 1)];
end
